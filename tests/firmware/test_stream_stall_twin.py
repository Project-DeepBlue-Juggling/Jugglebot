"""I-STREAM-1, tested on the FW 54 twin (and cross-checked on the real firmware): deep committed
Setpoint frames ride out a host delivery stall that FW 53 turned into a Hand STOP.

THE INVARIANT (design_stream_contract.txt, row I-STREAM-1).  With frames of N Knots, the first C
committed, the Hand grace g and the harness's own stamp-to-queue latency l:

    X_g = (C-2)T + g - l      a delivery delay up to X_g NEVER produces a Hand STOP, at any stroke
                              phase, stall-start offset or install timing;
    X_c = (N-2)T + g - l      up to X_c it never does either, absent a planner install landing in
                              the stall that changed a tentative Knot before the successor arrived.

What happens past X_g is the promotion rule (I-FW-20, leg_interp.cpp sched_apply): a successor
promoted before (C-1)T + g of the playing frame's stamp is accepted as FW 53 accepts it; after it, in
the tentative spans, it must pass the RESUME tolerances, else the Hand stops AT ONCE ("immediate",
Result.immediate: s_sched_stops does not move, tent_refused does) and latches with the refusal
semantics; past exhaustion, (N-1)T + g (g = 14 ms if the last span runs up faster than 50 rev/s, the
Hand C1 stop, else 20 ms) it STOPs as FW 53 does, from real plan Knots.

HOW THE CELLS ARE JUDGED.  Nothing is hard-coded: every cell derives its regime from the constants
(ti.sched_committed_end_us, ti.sched_exhaust_us, ti.HAND_C1_*) and the harness's own delivery
latency l = sc.L0.  The delayed successor reaches the lane t_rel = (j - kP)T + l + off + D after the
PLAYING frame's stamp (kP = j-1 at off 0, else j; D the delay), and t_rel against the committed end
and the exhaustion decides the outcome; a 4 ms guard band around each boundary (the 2 ms tick plus
arrival rounding) is not judged.  An install (sc.Install: Knots at plan time >= install + C*T of every
later-stamped frame follow a second stroke that diverges past the RESUME tolerances ~4 ms after
its first changed Knot) is VISIBLE to a tentative-region successor only if that frame is stamped
after the install and the comparison instant is >= 12 ms past the first changed Knot.

THE X TABLE is printed (pytest -s) and written to temp/probes/stream_stall_X_table.txt: per phase
the smallest delay (2 ms steps, off 0 = the worst phase, lead 0, newest-only drain) at which a Hand
STOP appears, with no install and with the worst of installs at 0/20/40/60 ms into the stall, for
7/4, 7/3 and 3/3.  The 3/3 row reproduces the FW 53 thresholds measured by
tests/firmware/test_stall_stop_guard_chain.py (peak-up C1 38 ms, slow-top 46, down 46): the whole
improvement comes from the frame depth, not from a grace or tolerance change.

The twin is the sweep back end; the native firmware (tests/firmware/native/stall_chain.cpp) is
cross-checked cell for cell on a coarser grid and skips without g++.
"""
from __future__ import annotations

import os
import sys

import pytest

_REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(_REPO, "tools", "probes"))

import stall_chain_probe as sc  # noqa: E402

ti = sc.ti

try:
    import importlib.util as _iu
    _spec = _iu.spec_from_file_location("cb_native_build", os.path.join(_REPO, "tests", "firmware", "native", "build.py"))
    _b = _iu.module_from_spec(_spec)
    _spec.loader.exec_module(_b)
    _HAVE_GPP = _b.have_gpp()
except Exception:                                   # pragma: no cover
    _HAVE_GPP = False

T_MS = sc.T_US / 1000.0
L_MS = sc.L0 / 1000.0                               # the harness's stamp -> queue latency
GUARD_MS = 4.0
HORIZON_MS = 60.0                                   # STOP / no-STOP cells only: the chain's tail is another test
PHASES = list(sc.QuinticStroke.PHASES)
J = {ph: sc.frame_for_stop(t) for ph, t in sc.QuinticStroke.PHASES.items()}
CONFIGS = [(7, 4), (7, 3), (3, 3)]   # 7/5 is no longer accepted (committed cap 4, FW 54 audit fix 3)
INSTALL_MS = (0.0, 20.0, 40.0, 60.0)                # an install landing this long into the stall
STROKE = sc.QuinticStroke()


def _fast_up_last_span(phase: str, nk: int, ck: int, kp: int) -> bool:
    """Does the playing frame's LAST span, continued to the C1 decision, run up faster than 50 rev/s?"""
    _, P, V = sc.frame_knots(STROKE.plan, kp, nk, ck)
    return ti.span_eval(P[nk - 2], V[nk - 2], P[nk - 1], V[nk - 1], ti.HAND_C1_S)[1] > ti.HAND_C1_STOP_MIN_UP_VEL_RPS


def _playing(phase: str, off_ms: float) -> int:
    return J[phase] - 1 if off_ms == 0 else J[phase]


def _bounds(phase: str, nk: int, ck: int, off_ms: float):
    """(committed_end_ms or None, exhaust_ms) of the playing frame, from the firmware's own functions."""
    kp = _playing(phase, off_ms)
    fast = _fast_up_last_span(phase, nk, ck, kp)
    exhaust = ti.sched_exhaust_us(ti.HAND_AXIS, nk) / 1000.0
    if fast:
        exhaust = ti.hand_c1_decide_us(nk) / 1000.0
    committed = ti.sched_committed_end_us(ti.HAND_AXIS, ck) / 1000.0 if ck < nk else None
    return committed, exhaust


def _t_rel_ms(phase: str, off_ms: float, d_ms: float) -> float:
    """When the delayed successor reaches the lane, relative to the playing frame's stamp."""
    return (J[phase] - _playing(phase, off_ms)) * T_MS + L_MS + off_ms + d_ms


def predicted_X(phase: str, nk: int, ck: int):
    """(X_g, X_c) in ms at the worst phase (off 0), from the constants and l."""
    kp = _playing(phase, 0)
    fast = _fast_up_last_span(phase, nk, ck, kp)
    g_c = ti.SCHED_GRACE_HAND_US / 1000.0
    g_x = ti.HAND_C1_STOP_GRACE_US / 1000.0 if fast else g_c
    x_c = (nk - 2) * T_MS + g_x - L_MS
    x_g = ((ck - 2) * T_MS + g_c - L_MS) if ck < nk else x_c
    return x_g, x_c


def _install_visible(phase: str, nk: int, ck: int, off_ms: float, d_ms: float, inst_ms: float):
    """True / False / None (between the bands: not judged): does the tentative-region successor differ from the
    playing frame's curve at the handover instant by clearly more / clearly less than the RESUME tolerances
    (hand: 0.05 rev, 8 rev/s, 1000 rev/s^2)?  Evaluated with the twin's own span functions on the two frames
    the lane holds (the playing frame, no install; the newest frame delivered at the end of the stall, with it)."""
    j, kp = J[phase], _playing(phase, off_ms)
    ins = sc.make_install(STROKE.plan, j, 0, int(round(off_ms * 1000)), inst_ms, ck)
    # newest-only drain: the delivered frame is the newest one whose nominal arrival fell inside the stall
    k_last = (j * sc.T_US + int(round(off_ms * 1000)) + int(round(d_ms * 1000)) - 1) // sc.T_US
    sp, Pp, Vp = sc.frame_knots(STROKE.plan, kp, nk, ck)
    ss, Ps, Vs = sc.frame_knots(STROKE.plan, k_last, nk, ck, ins)
    rp, rv, ra = ti.SCHED_RESUME_TOL_HAND
    worst = []
    for dt in (0.0, 2.0):                                   # the promotion tick is up to one tick after the arrival
        t = int(round((_t_rel_ms(phase, off_ms, d_ms) + dt) * 1000)) + sp
        po, vo, ao = ti.play_eval_n(sp, [[x] * 7 for x in Pp], [[x] * 7 for x in Vp], nk, 0, ti.SCHED_S_MAX_HAND, t)
        pn, vn, an = ti.play_eval_n(ss, [[x] * 7 for x in Ps], [[x] * 7 for x in Vs], nk, 0, ti.SCHED_S_MAX_HAND, t)
        worst.append((abs(pn - po) / rp, abs(vn - vo) / rv, abs(an - ao) / ra))
    if all(max(w) >= 2.0 for w in worst):
        return True
    if all(max(w) <= 0.5 for w in worst):
        return False
    return None


def run(phase, d_ms, off_ms=0.0, nk=7, ck=4, inst_ms=None, backend="twin", **kw):
    return sc.run(J[phase], d_ms, 0, int(off_ms * 1000), "newest", None, backend=backend, nk=nk, ck=ck,
                  install_ms=inst_ms, horizon_ms=kw.pop("horizon_ms", HORIZON_MS), **kw)


def first_stop(phase, nk, ck, inst_ms=None, off_ms=0.0, hi=200):
    for d in range(2, hi + 1, 2):
        if run(phase, d, off_ms, nk, ck, inst_ms).stop:
            return d
    return None


# ── the invariant ───────────────────────────────────────────────────────────────────────────────
@pytest.mark.parametrize("nk,ck", CONFIGS)
def test_regimes_follow_the_promotion_rule(nk, ck):
    """Every cell of delay x phase x stall-start offset x install timing lands in the regime the
    constants predict: ACCEPT up to the committed end (no STOP whatever the install: X_g), the
    tentative region (no STOP absent a visible install: X_c; an immediate stop + refusal latch with
    one), exhaustion beyond (a STOP, as in FW 53).  At 3/3 there is no tentative region."""
    judged = {"accept": 0, "tentative_ok": 0, "immediate": 0, "exhaust": 0}
    for ph in PHASES:
        for off in (0.0, 18.0):
            committed, exhaust = _bounds(ph, nk, ck, off)
            for d in range(2, 200, 4):
                for inst in ((None,) + INSTALL_MS):
                    t_rel = _t_rel_ms(ph, off, d)
                    if committed is not None and abs(t_rel - committed) <= GUARD_MS:
                        continue
                    if abs(t_rel - exhaust) <= GUARD_MS:
                        continue
                    r = run(ph, d, off, nk, ck, inst)
                    tag = (ph, nk, ck, off, d, inst)
                    cut = committed if committed is not None else exhaust
                    if t_rel < cut:
                        assert not r.stop, ("ACCEPT region stopped", tag, r)
                        judged["accept"] += 1
                    elif t_rel > exhaust:
                        assert r.stop and not r.immediate, ("exhaustion must STOP", tag, r)
                        judged["exhaust"] += 1
                    else:                                                  # the tentative spans
                        vis = None if inst is None else _install_visible(ph, nk, ck, off, d, inst)
                        if vis is None and inst is not None:
                            continue
                        if vis:
                            assert r.stop and r.immediate and r.hold_latched and r.tent_refused == 1 and r.refused >= 1, ("visible install must stop at once", tag, r)
                            judged["immediate"] += 1
                        else:
                            assert not r.stop and r.tent_refused == 0, ("a same-plan successor must ride through", tag, r)
                            judged["tentative_ok"] += 1
    print("judged cells (%d/%d): %s" % (nk, ck, judged))
    assert judged["accept"] > 100 and judged["exhaust"] > 20
    if ck < nk:
        assert judged["tentative_ok"] > 20 and judged["immediate"] > 5, judged        # the tentative region is exercised, not vacuous
    else:
        assert judged["tentative_ok"] == 0 and judged["immediate"] == 0


@pytest.mark.parametrize("nk,ck", CONFIGS)
def test_x_table(nk, ck):
    """The measured X table (smallest STOPping delay at the worst phase) against the closed form, and
    the written record."""
    rows = []
    for ph in PHASES:
        x_g, x_c = predicted_X(ph, nk, ck)
        f_none = first_stop(ph, nk, ck)
        f_inst = min([f for f in (first_stop(ph, nk, ck, i) for i in INSTALL_MS) if f is not None] or [None]) if ck < nk else f_none
        rows.append((ph, x_g, x_c, f_none, f_inst))
        # a STOP never appears at or below the predicted X, and appears within 6 ms of it
        assert f_none is not None and x_c < f_none <= x_c + 6.0, (ph, nk, ck, "no install", f_none, x_c)
        assert f_inst is not None and x_g < f_inst, (ph, nk, ck, "with install", f_inst, x_g)
        assert f_inst <= f_none
        if ck < nk:
            # with an install the first STOP is past X_g (the committed end) but it needs the install to
            # have diverged before arrival: strictly later than X_g, no later than the install-free exhaustion
            assert f_inst > x_g + 0.0
    hdr = "N/C %d/%d (T 25, l %.0f ms, newest-only drain, lead 0): smallest STOPping delay, ms (X_g / X_c predicted)" % (nk, ck, L_MS)
    lines = [hdr] + ["  %-9s X_g %5.1f  X_c %5.1f   no install: %4s   worst install: %4s" % (r[0], r[1], r[2], r[3], r[4]) for r in rows]
    print("\n".join(lines))
    d = os.path.join(_REPO, "temp", "probes")
    try:
        os.makedirs(d, exist_ok=True)
        with open(os.path.join(d, "stream_stall_X_table.txt"), "a") as f:
            f.write("\n".join(lines) + "\n")
    except OSError:                                                         # pragma: no cover
        pass
    if (nk, ck) == (3, 3):                                                  # FW 53's measured thresholds, reproduced
        assert [r[3] for r in rows] == [38, 46, 46], rows


def test_depth_is_the_whole_improvement():
    """Same grace, same tolerances, same stall: 7/4 tolerates >= 100 ms more than 3/3 at every phase,
    and lowering C (7/3) moves only X_g, not X_c (7/5, used before the committed cap, is not accepted)."""
    for ph in PHASES:
        x33 = first_stop(ph, 3, 3)
        x74 = first_stop(ph, 7, 4)
        x73 = first_stop(ph, 7, 3)
        assert x74 - x33 >= 100, (ph, x33, x74)
        assert abs(x73 - x74) <= 2, (ph, x74, x73)
    # an install changes the answer only for C < N and only past X_g
    assert first_stop("peak_up", 3, 3, 0.0) == first_stop("peak_up", 3, 3)


def test_past_x_g_a_visible_install_stops_at_once_and_latches():
    """The pinned FW 54 behaviour past X_g (the fail-soft unit handles what follows): peak-up, 7/4,
    delay 120 ms (the tentative spans), install 0 ms into the stall -> an immediate stop (s_sched_stops
    unmoved, tent_refused 1) and a refusal latch; the same stall without the install rides through."""
    r = run("peak_up", 120, 0.0, 7, 4, 0.0)
    assert r.stop and r.immediate and r.hold_latched and r.tent_refused == 1 and r.refused >= 1, r
    assert not r.resumed
    ok = run("peak_up", 120, 0.0, 7, 4, None)
    assert not ok.stop and not ok.hold_latched and ok.tent_refused == 0, ok


# ── the native cross-check ──────────────────────────────────────────────────────────────────────
KEY = lambda r: (r.stop, r.c1, r.immediate, r.refused, r.hold_latched, r.tent_refused, r.promo_step,
                 r.t_exceed_ms, r.t_latch_ms, r.resumed)


@pytest.mark.skipif(not _HAVE_GPP, reason="g++ not available (the Jetson run is authoritative)")
@pytest.mark.parametrize("nk,ck,installs", [(7, 4, (None, 0.0, 40.0)), (3, 3, (None,))])
def test_twin_equals_native(nk, ck, installs):
    """The twin reproduces the REAL firmware on a coarse grid (the full sweep agreed cell for cell when
    this was written; see the logbook/handoff for the count)."""
    n = 0
    for ph in PHASES:
        for d in (30, 50, 66, 70, 90, 120, 140, 150, 170):
            for off in (0.0, 12.0):
                for inst in installs:
                    t = run(ph, d, off, nk, ck, inst, horizon_ms=450.0)
                    nat = run(ph, d, off, nk, ck, inst, backend="native", horizon_ms=450.0)
                    assert KEY(t) == KEY(nat), (ph, d, off, inst, t, nat)
                    n += 1
    assert n >= 54


# ── twin parity pieces the sweeps do not isolate ────────────────────────────────────────────────
def _lane(nk, ck, base=100.0, slope=0.0, t0=1_000_000_000):
    """A twin with one scheduled frame (every axis a constant-velocity line) queued at t0."""
    it = ti.TeensyLegInterp([-1e9] * 6, [1e9] * 6)
    L = lambda x: [x] * 7
    P = [L(base + slope * k * 0.025) for k in range(nk)]
    V = [L(slope) for _ in range(nk)]
    verdict = it.sched_on_setpoint(t0, t0, P[0], P[1], P[2], V[0], V[1], V[2], has_hand=True,
                                   frame_knots=nk, committed_knots=ck, knots_u=P[3:], knots_v=V[3:])
    return it, verdict, t0


def test_ingest_validation_drops_bad_depth_whole():
    for nk, ck in [(2, 2), (8, 4), (5, 1), (5, 6), (5, 5), (7, 5), (7, 7)]:   # C > 4: the committed cap (audit fix 3)
        it2 = ti.TeensyLegInterp([-1e9] * 6, [1e9] * 6)
        L = lambda x: [x] * 7
        assert it2.sched_on_setpoint(1, 1, L(0), L(0), L(0), L(0), L(0), L(0), has_hand=True, frame_knots=nk, committed_knots=ck) == "invalid"
        assert it2.sched_depth_drops == 1 and it2.sched_frames == 0 and not it2._sq
    assert _lane(7, 4)[1] == "sched" and _lane(3, 3)[1] == "sched" and _lane(4, 4)[1] == "sched"
    assert ti.SCHED_COMMITTED_KNOTS_ACCEPT_MAX == 4
    it = ti.TeensyLegInterp([-1e9] * 6, [1e9] * 6)
    L = lambda x: [x] * 7
    nan = L(0.0)
    nan[6] = float("nan")
    assert it.sched_on_setpoint(1, 1, L(0), L(0), L(0), L(0), L(0), L(0), has_hand=True, frame_knots=4, committed_knots=4,
                                knots_u=[nan], knots_v=[L(0)]) == "invalid"                        # a non-finite deep Knot
    assert it.sched_on_setpoint(1, 1, L(0), L(0), L(0), L(0), L(0), L(0), has_hand=True, full=False, frame_knots=4,
                                committed_knots=4, knots_u=[L(0)], knots_v=[L(0)]) == "invalid"    # deep without the full knot set
    assert it.sched_depth_drops == 2


def test_exhaustion_is_the_frames_own_cover_plus_grace():
    for nk in (3, 5, 7):
        it, _, t0 = _lane(nk, 3)
        it.tick_hand(t0 / 1e6, fb_rev=100.0)                    # promotes the frame
        t_exh = t0 + ti.sched_exhaust_us(ti.HAND_AXIS, nk)
        it.tick_hand((t_exh - 2000) / 1e6, fb_rev=100.0)
        assert it.sched_stops == 0
        it.tick_hand(t_exh / 1e6, fb_rev=100.0)
        assert it.sched_stops == 1, nk
        # the legs' grace is 10 ms longer than the Hand's, at every depth
        assert ti.sched_exhaust_us(0, nk) - ti.sched_exhaust_us(ti.HAND_AXIS, nk) == 10_000


def test_leg_guard_reference_lags_one_span():
    """I-FW-21 as landed: u0 through spans 0-1, then the start Knot of the previous span; at 3 Knots always u0."""
    for nk, expect in ((7, {0: 0, 1: 0, 2: 1, 3: 2, 4: 3, 5: 4}), (3, {0: 0, 1: 0, 2: 0})):
        it, _, t0 = _lane(nk, 3, base=10.0, slope=2.0)
        for span, r in expect.items():
            now = t0 + span * 25_000 + 5_000
            it.tick(now / 1e6, [0.0] * 6)
            assert it.leg_guard_ref[0] == pytest.approx(10.0 + 2.0 * r * 0.025), (nk, span)


def test_counters_promo_step_and_tent_refused():
    """A successor with a step inside the committed region is accepted and counted (promo_step); in the
    tentative region the same step is refused (tent_refused), and the 3/3 frame never reaches that branch."""
    for nk, ck, at_ms, want in ((7, 4, 60, (1, 0)), (7, 4, 110, (0, 1)), (3, 3, 60, (1, 0))):
        it, _, t0 = _lane(nk, ck)
        it.tick_hand(t0 / 1e6, fb_rev=100.0)
        L = lambda x: [x] * 7
        t1 = t0 + 25_000
        it.sched_on_setpoint(t1, t1, L(101.0), L(101.0), L(101.0), L(0.0), L(0.0), L(0.0), has_hand=True,
                             frame_knots=nk, committed_knots=ck, knots_u=[L(101.0)] * (nk - 3), knots_v=[L(0.0)] * (nk - 3))
        # the successor is due at its own stamp, so deliver it late by re-stamping: promotion happens at t >= stamp
        it.tick_hand((t0 + at_ms * 1000) / 1e6, fb_rev=100.0)
        g = it._sg[1]
        assert (g.promo_step, g.tent_refused) == want, (nk, ck, at_ms, g.promo_step, g.tent_refused)


def _c1_lane(refuse_ms):
    """Audit fix 1: a 7/4 Hand frame moving up and accelerating (60 + 300 t rev/s: 109 rev/s at the C1
    decision, 6T + 14 = 164 ms), ticked at odd ms of its stamp, refused at refuse_ms (None: no successor) by a
    successor 0.3 rev off. Returns (entry_us - t0, ep, ev, c1, final_p)."""
    t0 = 1_000_000_000
    it = ti.TeensyLegInterp([-1e9] * 6, [1e9] * 6)
    p = lambda t: 0.5 + 60.0 * t + 150.0 * t * t
    v = lambda t: 60.0 + 300.0 * t

    def frame(k, off):
        P = [[p((k + j) * 0.025) + off] * 7 for j in range(7)]
        V = [[v((k + j) * 0.025)] * 7 for j in range(7)]
        st = t0 + k * 25_000
        return it.sched_on_setpoint(st, st, P[0], P[1], P[2], V[0], V[1], V[2], has_hand=True,
                                    frame_knots=7, committed_knots=4, knots_u=P[3:], knots_v=V[3:])
    assert frame(0, 0.0) == "sched"
    g = it._sg[1]
    snap = None
    for ms in range(1, 401, 2):
        if refuse_ms is not None and ms == refuse_ms:
            assert frame(5, 0.3) == "sched"
        it.tick_hand((t0 + ms * 1000) / 1e6, fb_rev=g.ep[ti.HAND_AXIS] if g.phase else p(ms / 1000.0))
        if snap is None and g.phase == ti.SCHED_STOP:
            snap = (g.t0_us - t0, g.ep[ti.HAND_AXIS], g.ev[ti.HAND_AXIS], g.c1_stop)
    assert g.phase == ti.SCHED_HOLD
    return snap + (g.ep[ti.HAND_AXIS],)


def test_tentative_refusal_past_the_c1_decision_takes_the_c1_path():
    """Audit fix 1 (BLOCKING), twin side of the native case: a refusal in the tick that first reaches the C1
    decision instant (165 ms; promotion runs before the advance) stops at EXACTLY 164 ms on the ordinary C1
    curve; at 167 ms the ordinary stop already runs; at 163 ms it is an I-FW-20 stop at the refusing tick."""
    ordinary = _c1_lane(None)
    assert ordinary[0] == 164_000 and ordinary[3]
    assert _c1_lane(165) == ordinary
    assert _c1_lane(167) == ordinary
    before = _c1_lane(163)
    assert before[0] == 163_000 and before[3] and before[4] < ordinary[4]


def test_refused_deep_frame_guard_reference_is_its_i_fw_21_knot():
    """Audit fix 2, twin side: a refusal leaves the refused frame's Knot sched_guard_ref_knot(nk, now - t_start)
    as the guard reference (Knot 3 at 101 ms into a 7-Knot frame), and u0 at every instant of a 3-Knot frame."""
    assert [ti.sched_guard_ref_knot(3, e) for e in range(0, 50_000, 1_000)] == [0] * 50
    assert [ti.sched_guard_ref_knot(7, e * 1000) for e in (0, 49, 50, 74, 75, 101, 149)] == [0, 0, 1, 1, 2, 3, 4]
    t0 = 1_000_000_000
    it = ti.TeensyLegInterp([-1e9] * 6, [1e9] * 6)
    L = lambda x: [x] * 7

    def line(k, off=0.0):
        return [L(0.5 + 8.0 * 0.025 * (k + j) + (off if k + j >= 5 else 0.0)) for j in range(7)]
    V = [L(8.0)] * 7
    P = line(0)
    assert it.sched_on_setpoint(t0, t0, P[0], P[1], P[2], V[0], V[1], V[2], frame_knots=7, committed_knots=4,
                                knots_u=P[3:], knots_v=V[3:]) == "sched"
    for ms in range(0, 126, 2):
        it.tick((t0 + ms * 1000) / 1e6, [0.0] * 6)
    Q = line(1, 0.05)
    st = t0 + 25_000
    assert it.sched_on_setpoint(st, st, Q[0], Q[1], Q[2], V[0], V[1], V[2], frame_knots=7, committed_knots=4,
                                knots_u=Q[3:], knots_v=V[3:]) == "sched"
    it.tick((t0 + 126_000) / 1e6, [0.0] * 6)
    g = it._sg[0]
    assert g.tent_refused == 1 and g.latched
    assert it.leg_guard_ref[0] == pytest.approx(Q[3][0]) and it.base_pos[0] == pytest.approx(Q[3][0])


# ── the fresh-REST residual (I-WIRE-8, owner decision 2026-11-29) ───────────────────────────────
_REST_P0 = 5.0                                      # the Hand's held-REST position (rev)


def _rewrite_stall(monkeypatch, delta_rev, delay_ms):
    """7/4 closed loop (emitter -> HoldLogic -> twin lane): the Hand at held REST at ``_REST_P0``, the emitter
    stalls ``delay_ms``, and the frame delivered at its end carries every Knot displaced by ``delta_rev`` from
    the held position (v = 0 at the displaced Knots, the onset's rate is below the 8 rev/s RESUME tolerance),
    exactly the shape of an un-rebased fresh REST's rewrite of held-rest Knots.  The displacement starts at the
    first Knot the stalled frame carries, so the comparison instant sees all of ``delta_rev`` (a rewrite that
    only starts later in the frame shows less)."""
    def displaced(plan, j, lead, off_us, install_ms, ck):
        at = (j * sc.T_US - lead * sc.T_US + sc.L0 + off_us) * 1e-6 + install_ms * 1e-3
        return sc.Install(at, lambda t: (_REST_P0 + delta_rev, 0.0))
    monkeypatch.setattr(sc, "make_install", displaced)
    return sc.run_closed_loop(200, delay_ms, "emitter", plan=lambda t: (_REST_P0, 0.0),
                              install_ms=-2.0, nk=7, ck=4)


@pytest.mark.parametrize("delay_ms", (100, 120))
def test_a_fresh_rest_rewrite_over_the_resume_tolerance_stops_the_hand_from_rest_without_a_latch(monkeypatch, delay_ms):
    """The documented residual: a stall past the promotion window ((C-1)T + g = 95 ms for the Hand at C=4) that
    coincides with an un-rebased fresh REST whose rewrite is the C=4 envelope (0.0689 rev, over the 0.05 rev
    Hand RESUME tolerance).  Measured on the twin 2026-11-29: the successor is refused in the tentative spans
    (TENT_REFUSAL_STOP, tent_refused), the Hand stops AT ONCE from rest (stop travel 0.000 rev, so there is
    no motion to stop), the forwarder hold (HoldLogic, driven from the STOP event) keeps the Hand at the held
    position, and the Guard never latches: peak commanded-vs-actual deviation 0.0689 rev against the 2.5 rev
    MAX_DEVIATION (a 36x margin).  The Attempt ends as LANE_REFUSED upstream; this test pins the firmware
    and forwarder half, and fails if the envelope ever buys a larger consequence."""
    delta = 0.06890625          # fresh_rest_rewrite_bound_rev(4), pinned in test_committed_knots_contract
    r = _rewrite_stall(monkeypatch, delta, delay_ms)
    assert r.stop and r.kind == "TENT_REFUSAL_STOP", r
    assert abs(r.final_p - _REST_P0) < 1e-6, ("a stop from rest travels nothing", r.final_p)
    assert r.hold_frames > 0 and r.hold_err is not None and r.hold_err < 1e-6, r.hold_frames
    assert not r.latched, "the MAX_DEVIATION Guard latched"
    assert r.exceed_after_stop == 0
    assert r.dev_max == pytest.approx(delta, abs=1e-3) and r.dev_max < sc.GUARD_REV / 30, r.dev_max
    print("fresh-REST over-tolerance rewrite, delay %d ms: %s, stop travel %.6f rev, dev_max %.4f rev, "
          "hold frames %d" % (delay_ms, r.kind, r.final_p - _REST_P0, r.dev_max, r.hold_frames))


@pytest.mark.parametrize("delay_ms", (100, 120, 140))
def test_a_fresh_rest_rewrite_under_the_resume_tolerance_is_accepted_and_nothing_stops(monkeypatch, delay_ms):
    """The mirror: the MEASURED C=4 rewrite (0.046 rev, under the 0.05 rev tolerance) in the same stall is
    accepted (promoted past the tentative spans), no STOP, no refusal, no hold frame, no latch."""
    r = _rewrite_stall(monkeypatch, 0.046, delay_ms)
    assert not r.stop and r.kind is None, r
    assert r.hold_frames == 0 and r.withheld == 0 and not r.latched and not r.ever_latched, r
    assert r.dev_max == pytest.approx(0.046, abs=1e-3) and r.dev_max < ti.SCHED_RESUME_TOL_HAND[0]
