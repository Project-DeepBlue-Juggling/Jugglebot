"""I-STREAM-2 (proposed): the stream forwarder's hold logic, closed loop against the FW 54 twin.

**I-STREAM-2:** while the forwarder lives, a STOP or refusal MUST NOT produce a guard latch: after
an event, no frame discontinuous with the reported stop curve leaves the forwarder, and the stopped
group is held at the final position until the arm edge.

The decision logic is :class:`teensy_link.stream_hold.HoldLogic` (pure, injected wall clock); the
loop is ``tools/probes/stall_chain_probe.py`` ``run_closed_loop``: emitter -> HoldLogic -> the twin
lane (``teensy_interp.py``, 500 Hz, the 10 Hz fault task, a 4 ms-lag encoder) -> the FW 54 edge
detector's STOP_EVENT records (2 ms after the ISR edge, copies at +2 / +5 ms) -> HoldLogic.  The
same frame schedule is replayed into the native firmware build (``tests/firmware/native/stall_chain.cpp``)
for the cross-check.  Synthetic stroke: up 1 -> 9 rev at 60 rev/s peak, 150 ms dwell, down at 30 rev/s.

What the firmware does with the hold frames (walk, VERIFIED below on the twin and the native build,
not assumed).  A forwarder-side stall at peak-up, N/C = 3/3, 100 ms: the Hand's cover runs out with
the last span moving up at ~57 rev/s, so the lane enters the C1 stop (-4500 rev/s^2, then a
3.5e5 rev/s^3 ramp-out; ~13 ms, ~0.37 rev).  The event reaches the forwarder 2 ms after the edge.
On wake (R1) the forwarder reads the event first; the newest emitter frame then fails the R2 resume
test against the C1 curve, so it is NOT sent and a hold frame (Hand Knots all at the event's final
position, v = 0) goes out instead.  If it lands while the lane is still in STOP it is refused, the
group latches and the guard reads the hold's u0 = final position against an encoder decelerating
onto it: |deviation| <= the stop distance plus the encoder lag, measured 0.236 rev worst over the
grid.  Once the lane is in HOLD the next hold frame is continuous, promoted, and the latch clears.
With the hold logic switched off (the pre-U7 forwarder, ``hold_enabled=False``) the same scenarios
latch the MAX_DEVIATION E-STOP (3.4-4.2 rev) - test (f) is the regression proof.

Run: ``pytest tests/teensy_link/test_stream_forwarder_hold.py -v -s`` (-s prints the margins).
"""
from __future__ import annotations

import os
import socket
import sys
import time
import types

import pytest

_REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(_REPO, "tools", "probes"))
import stall_chain_probe as scp  # noqa: E402

import teensy_link.stop_event as se  # noqa: E402
from teensy_link import stream_hold as sh  # noqa: E402
import udp_protocol as gen  # noqa: E402

GUARD = scp.GUARD_REV
J = {ph: scp.frame_for_stop(t) for ph, t in scp.QuinticStroke.PHASES.items()}
PHASES = ("peak_up", "top_slow", "down")
DELAYS = (60, 100, 150, 200, 240)
CONFIGS = ((7, 4), (3, 3))


def _check_install(r, label):
    """An install run: the `diverging` install grows without bound (it exists to cross the RESUME
    tolerances), so a lane that keeps playing it (no stop, or a continuous resume) follows a plan
    hundreds of rev away and the plant model's lag reads as deviation - not the chain under test.
    The I-STREAM-2 assertions apply to the runs that stop and are held; the others must show the
    forwarder did not interfere."""
    if r.stop and not r.resumed:
        _check_no_latch(r, label)
    else:
        assert r.hold_frames == 0 and r.withheld == 0, label


def _check_no_latch(r, label):
    margin = GUARD - r.dev_max
    print("%s: stop=%s %s dev_max=%.3f (margin %.3f rev) hold_frames=%d withheld=%d hold_err=%s"
          % (label, r.stop, r.kind, r.dev_max, margin, r.hold_frames, r.withheld, r.hold_err))
    assert not r.latched, label + ": the MAX_DEVIATION E-STOP latched"
    assert r.exceed_after_stop == 0, label + ": hand_dev_over_ticks rose after the STOP"
    assert r.dev_max < GUARD, label
    if r.hold_frames:
        assert r.hold_err is not None and r.hold_err < 1e-6, label + ": not held at the event's final position"
        assert r.moving_after_event == 0, label + ": a moving Hand frame left after the stop was known"


# ── (a) forwarder-side stalls, with and without an install that changes tentative Knots ────────────
@pytest.mark.parametrize("nk,ck", CONFIGS)
@pytest.mark.parametrize("phase", PHASES)
@pytest.mark.parametrize("install", (None, 0.0))
def test_a_forwarder_stall_never_latches(nk, ck, phase, install):
    for d in DELAYS:
        r = scp.run_closed_loop(J[phase], d, "forwarder", nk=nk, ck=ck, install_ms=install,
                                horizon_ms=450.0 if install is None else 80.0)
        label = "fwd %s %d/%d d=%d inst=%s" % (phase, nk, ck, d, install)
        (_check_no_latch if install is None else _check_install)(r, label)


# ── (b) emitter-side stalls: forwarder alive, frames stop arriving ─────────────────────────────────
@pytest.mark.parametrize("nk,ck", CONFIGS)
@pytest.mark.parametrize("phase", PHASES)
@pytest.mark.parametrize("install", (None, 0.0))
def test_b_emitter_stall_never_latches_and_holds_at_once(nk, ck, phase, install):
    for d in DELAYS:
        r = scp.run_closed_loop(J[phase], d, "emitter", nk=nk, ck=ck, install_ms=install,
                                horizon_ms=450.0 if install is None else 80.0)
        label = "emit %s %d/%d d=%d inst=%s" % (phase, nk, ck, d, install)
        (_check_no_latch if install is None else _check_install)(r, label)
        if r.hold_frames:
            # the first datagram after the forwarder knew of the stop was a hold ...
            assert r.first_send_after_event_is_hold, label
            # ... and every hold went out within one frame period of what triggered it (a refusal
            # event, or the frame that failed R2: then it is the same wake)
            lat = r.logic.ev_to_hold_ms
            assert lat and max(lat) <= 25.0, (label, lat)


# ── (c) every event datagram lost: the exhaustion prediction alone ─────────────────────────────────
@pytest.mark.parametrize("where", ("forwarder", "emitter"))
@pytest.mark.parametrize("nk,ck", CONFIGS)
def test_c_all_events_lost_prediction_holds(where, nk, ck):
    activations = 0
    for phase in PHASES:
        for d in DELAYS:
            r = scp.run_closed_loop(J[phase], d, where, nk=nk, ck=ck, lose_events=True)
            _check_no_latch(r, "lost %s %s %d/%d d=%d" % (where, phase, nk, ck, d))
            activations += r.logic.predicted_activations
    assert activations > 0, "the prediction never engaged: the scenarios did not exercise it"


# ── (d) slow-top stop: the continuous frame is forwarded and the stream resumes, no hold ───────────
@pytest.mark.parametrize("where", ("forwarder", "emitter"))
@pytest.mark.parametrize("nk,ck,d", [(7, 4, 150), (7, 4, 200), (3, 3, 60), (3, 3, 100), (3, 3, 150)])
def test_d_slow_top_stop_resumes(where, nk, ck, d):
    r = scp.run_closed_loop(J["top_slow"], d, where, nk=nk, ck=ck)
    assert r.stop and r.kind == "C2_STOP"
    assert r.resumed and r.hold_frames == 0 and r.withheld == 0
    assert not r.latched and not r.ever_latched and r.logic.r2_passed > 0


# ── (e) release only at the arm edge ───────────────────────────────────────────────────────────────
def _rec(seq, group, kind, final=5.0, entry_us=0, flags=0):
    z = (0.0,) * 7
    fp = (0.0,) * 6 + (final,) if group == 1 else z
    return se.StopEventRecord(
        ev_seq=seq, group=group, kind=kind, flags=flags, repeat=0, entry_wall_us=entry_us, entry_mono_us=entry_us,
        isr_mono_us=entry_us, tx_mono_us=entry_us, stop_d_s=0.0, play_t_start_wall_us=None,
        edge_frame_t_start_wall_us=None, entry_p=fp, entry_v=z, entry_a=z, final_p=fp, sched_stops=0,
        sched_hand_c1_stops=0, sched_refused=0, g_stops=0, g_refused=0, g_resumes=0, g_tent_refused=0,
        ev_overflow=0, dn_port_seq_gaps={})


def test_e_release_only_by_the_arm_edge_closed_loop():
    """A held run (peak-up, 3/3, 100 ms forwarder stall): a duplicated stop event, a RESUME event and a
    STALE hold_clear (arm edge before the hold) mid-run leave the hold in place; a hold_clear for an arm
    edge after the hold began releases it."""
    seen = {}

    def actions(now, logic):
        if logic.hold[1] and 'since' not in seen:
            seen['since'] = now
        s = seen.get('since')
        if s is not None and now == s + 50_000:
            last = logic._last_ev_seq[1]
            logic.on_event(_rec(last, 1, gen.StopEventKind.C1_STOP), now)        # duplicate copy
            logic.on_event(_rec(last + 100, 1, gen.StopEventKind.RESUME), now)   # a RESUME
            logic.hold_clear(s - 1_000, now)                                     # an arm edge BEFORE the hold
            seen['after_noise'] = logic.hold[1]
    r = scp.run_closed_loop(J["peak_up"], 100, "forwarder", nk=3, ck=3, actions=actions)
    assert seen.get('after_noise') is True
    _check_no_latch(r, "release")
    assert r.logic.hold[1] and r.hold_err < 1e-6
    lg = r.logic
    lg.hold_clear(seen['since'] + 1_000, seen['since'] + 500_000)
    assert not lg.hold[1] and lg.stop[1] is None
    # the prediction basis is now the last HOLD frame (sent after that arm edge): a stop from rest
    pred = lg._prediction(1, lg.last_send_us)
    assert pred is None or (pred.entry_v[6] == 0.0 and abs(pred.final_p[6] - r.final_p) < 1e-6)
    n = lg.hold_clears
    lg.hold_clear(seen['since'] + 1_000, seen['since'] + 600_000)                # duplicate: harmless
    assert lg.hold_clears == n


def test_e_resume_or_duplicate_never_releases_unit():
    lg = sh.HoldLogic()
    lg.on_event(_rec(1, 1, gen.StopEventKind.TENT_REFUSAL_STOP, final=4.0, entry_us=1_000), 2_000)
    assert lg.hold[1] and lg.hold_final[1][6] == 4.0
    lg.on_event(_rec(1, 1, gen.StopEventKind.TENT_REFUSAL_STOP, final=9.0), 3_000)    # duplicate
    lg.on_event(_rec(2, 1, gen.StopEventKind.RESUME), 4_000)
    assert lg.hold[1] and lg.hold_final[1][6] == 4.0
    lg.hold_clear(1_500, 5_000)                  # arm edge before the hold began (stale message)
    assert lg.hold[1]
    lg.hold_clear(2_500, 6_000)
    assert not lg.hold[1]


def test_e_late_copy_of_an_older_edge_does_not_clear_a_newer_stop():
    # Edge 5 must be a genuinely MISSING edge (4 seen, then 6): the deduper reads an older seq that was
    # never missing as a bridge reboot (a new epoch, which resets the per-group staleness since the
    # 2026-11-29 audit fix), so this late copy is stale only when edge 5 was in the gap.
    lg = sh.HoldLogic()
    lg.on_event(_rec(4, 1, gen.StopEventKind.C2_STOP, final=3.0), 900)
    lg.on_event(_rec(6, 1, gen.StopEventKind.C2_STOP, final=3.0), 1_000)
    lg.on_event(_rec(5, 1, gen.StopEventKind.RESUME), 1_200)       # edge 5's late copy
    assert lg.stop[1] is not None and lg.events_stale == 1 and lg.epochs == 0


def test_e_without_hold_clear_or_group_state_a_hold_is_never_released():
    """The bridge (stream_forwarder flag on) sends hold_clear only at a CONFIRMED arm edge
    (teensy_bridge_node._fwd_hold_on_heartbeat) and group_state 'stop' only for a STOP record no event
    covered. Without them the forwarder's safe behaviour is: a stop that holds stays held for ever -- not by
    ticking time, not by RESUME events, duplicates, or a later (different) stop event -- and the hold
    frames keep their 25 ms cadence. While armed, the only release is hold_clear (the other release is
    the forwarder's next ENABLE edge, HoldLogic.arm_edge: tests (p))."""
    lg = sh.HoldLogic()
    lg.on_event(_rec(1, 1, gen.StopEventKind.TENT_REFUSAL_STOP, final=4.0, entry_us=1_000), 2_000)
    assert lg.hold[1]
    src = gen.Setpoint()
    lg.last_emitter, lg.last_emitter_us = src, 2_000
    lg.last_sent, lg.last_send_us = src, 2_000
    sent = 0
    for k in range(1, 400):                          # 10 s of wakes at 25 ms
        now = 2_000 + k * 25_000
        if lg.tick(now) is not None:
            sent += 1
        if k == 100:
            lg.on_event(_rec(2, 1, gen.StopEventKind.RESUME), now)
        if k == 200:
            lg.on_event(_rec(3, 1, gen.StopEventKind.C2_STOP, final=9.0), now)
        assert lg.hold[1], k
    assert lg.hold_clears == 0
    assert lg.hold_final[1][6] in (4.0, 9.0)


# ── (f) the regression proof: with the hold logic off, the same scenarios latch ────────────────────
@pytest.mark.parametrize("where", ("forwarder", "emitter"))
@pytest.mark.parametrize("phase", ("peak_up", "down"))
def test_f_without_the_hold_logic_the_scenarios_latch(where, phase):
    for d in DELAYS:
        off = scp.run_closed_loop(J[phase], d, where, nk=3, ck=3, hold_enabled=False)
        on = scp.run_closed_loop(J[phase], d, where, nk=3, ck=3, hold_enabled=True)
        print("%s %s d=%d: off dev %.3f latched=%s | on dev %.3f latched=%s"
              % (where, phase, d, off.dev_max, off.latched, on.dev_max, on.latched))
        assert off.latched and off.dev_max > GUARD
        assert not on.latched
    # deep frames: the refusal latch (the guard on a refused frame's u0) still engages without the logic
    off = scp.run_closed_loop(J["down"], 200, where, nk=7, ck=4, hold_enabled=False)
    assert off.ever_latched and off.dev_max > 1.0


# ── (g) R1: an event and a frame both queued -> the event is processed first ───────────────────────
def _forwarder(tmp_path, **kw):
    import teensy_link.stream_forwarder as sf
    a, b = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("127.0.0.1", 0))
    ev = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    ev.bind(("127.0.0.1", 0))
    port = ev.getsockname()[1]
    ev.close()
    fwd = sf.StreamForwarder(control=b, sub_addr="tcp://127.0.0.1:1", teensy_addr=rx.getsockname(),
                             event_addr=("127.0.0.1", port), **kw)
    return sf, fwd, a, rx, port


def test_g_events_are_processed_before_frames(tmp_path):
    sf, fwd, parent, rx, port = _forwarder(tmp_path)
    order = []
    fwd._hold.on_event = lambda rec, now: order.append(('event', rec.ev_seq))
    fwd._forward = lambda cmd, now: order.append(('frame', cmd['seq']))
    frames = [{'seq': 7}]
    fwd._recv_one = lambda: frames.pop(0) if frames else None
    fwd._enabled, fwd._link_allowed = True, True
    fwd._pump = types.SimpleNamespace(_prev_pos=None, frames_built=0, frames_rejected=0,
                                     _ff_frames=0)
    fwd._send_hold_tick = lambda: None
    raw = _encode_event(42)
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.sendto(raw, ("127.0.0.1", port))
    time.sleep(0.05)
    calls = {'n': 0}
    orig_send = fwd._send_stats

    def stop_after_one():
        calls['n'] += 1
        fwd._stop = True
        orig_send()
    fwd._send_stats = stop_after_one
    fwd.run()
    assert order[:2] == [('event', 42), ('frame', 7)], order
    s.close(), rx.close(), parent.close()


def _encode_event(seq):
    z = [0.0] * 7
    m = gen.StopEvent(ev_seq=seq, group=1, kind=int(gen.StopEventKind.C1_STOP), flags=int(gen.StopEventFlags.C1_CURVE),
                      repeat=0, entry_wall_us=1, entry_mono_us=1, isr_mono_us=1, tx_mono_us=1, stop_d_s=0.01,
                      play_t_start_wall_us=0, edge_frame_t_start_wall_us=0, entry_p=z, entry_v=z, entry_a=z,
                      final_p=z, sched_stops=0, sched_hand_c1_stops=0, sched_refused=0, g_stops=0, g_refused=0,
                      g_resumes=0, g_tent_refused=0, ev_overflow=0, dn_port=[0] * len(gen.StopEvent().dn_port),
                      dn_port_seq_gaps=[0] * len(gen.StopEvent().dn_port_seq_gaps))
    return gen.encode_frame(int(gen.MsgType.STOP_EVENT), seq & 0xFFFF, m.pack())


# ── the bench-only fault hook ──────────────────────────────────────────────────────────────────────
def test_fault_hook_refused_without_the_flag(tmp_path):
    sf, fwd, parent, rx, _ = _forwarder(tmp_path)
    fwd._handle({'t': sf.MSG_FAULT_DELAY, 'ms': 100})
    assert fwd._fault_delay_ms == 0.0 and fwd.fault_refused_total == 1
    rx.close(), parent.close()


def test_fault_hook_stalls_once_with_the_flag(tmp_path):
    slept = []
    sf, fwd, parent, rx, _ = _forwarder(tmp_path, allow_fault_injection=True, sleep=slept.append)
    fwd._handle({'t': sf.MSG_FAULT_DELAY, 'ms': 120})
    fwd._handle({'t': sf.MSG_FAULT_DELAY, 'ms': 5000})     # out of range: refused, the 120 stands
    assert fwd._fault_delay_ms == 120.0 and fwd.fault_refused_total == 1
    ready = {fwd._sub: 1}
    fwd._poller.poll = lambda t: list(ready.items())
    fwd._send_stats = lambda: setattr(fwd, '_stop', True)
    fwd.run()
    assert slept == [0.12] and fwd.fault_delays_total == 1 and fwd._fault_delay_ms == 0.0
    rx.close(), parent.close()


def test_cli_flag_is_off_by_default():
    import teensy_link.stream_forwarder as sf
    import inspect
    src = inspect.getsource(sf.main)
    assert "'--allow-fault-injection', action='store_true'" in src


# ── the native cross-check: the closed loop's frame schedule replayed into the real firmware ───────
def _native_or_skip():
    try:
        return scp.native_binary()
    except Exception as e:  # noqa: BLE001
        pytest.skip("native build unavailable: %r" % (e,))


@pytest.mark.parametrize("nk,ck,d", [(3, 3, 100), (3, 3, 200), (7, 4, 200), (7, 4, 240)])
def test_native_cross_check_peak_up(nk, ck, d):
    binary = _native_or_skip()
    r = scp.run_closed_loop(J["peak_up"], d, "forwarder", nk=nk, ck=ck)
    end = r.sent[-1][0] + 100_000
    enc0 = scp.QuinticStroke().plan((r.sent[0][1] - scp.T0) / 1e6)[0]
    nat = scp.run_native_frames(r.sent, enc0, end, nk, ck, binary)
    print("peak_up %d/%d d=%d: twin dev %.4f latched=%s | native dev %.4f latched=%s stop=%s c1=%s"
          % (nk, ck, d, r.dev_max, r.latched, abs(nat.dev_max), nat.latched, nat.stop, nat.c1))
    assert r.hold_frames > 0 and nat.stop
    assert not nat.latched and abs(nat.dev_max) < GUARD
    assert abs(abs(nat.dev_max) - r.dev_max) < 0.05


# ── (h) the parent side of the relay: ForwarderProcess keeps stop_event apart from stats ──────────
def test_h_parent_collects_relayed_events_apart_from_stats_bounded():
    import msgpack
    import teensy_link.stream_forwarder as sf
    a, b = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    fp = sf.ForwarderProcess._for_socket(a)
    try:
        b.send(msgpack.packb({'t': sf.MSG_STATS, 'n': 1}, use_bin_type=True))
        for k in range(sf.STOP_EVENT_RELAY_MAX + 3):
            b.send(msgpack.packb({'t': sf.MSG_STOP_EVENT, 'raw': b'x%d' % k, 'rx_wall_us': k},
                                 use_bin_type=True))
        b.send(msgpack.packb({'t': sf.MSG_STATS, 'n': 2}, use_bin_type=True))
        got = fp.drain_stats()
        assert [m['n'] for m in got] == [1, 2]            # the stats reader is unchanged
        ev = fp.take_stop_events()
        assert len(ev) == sf.STOP_EVENT_RELAY_MAX and fp.stop_events_lost == 3
        assert ev[0]['rx_wall_us'] == 3 and ev[-1]['raw'] == b'x%d' % (sf.STOP_EVENT_RELAY_MAX + 2)
        assert fp.take_stop_events() == []
    finally:
        a.close(), b.close()


def test_h_the_relay_carries_the_forwarder_receipt_time(tmp_path):
    import msgpack
    sf, fwd, parent, rx, port = _forwarder(tmp_path, wall_us=lambda: 123_456)
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        raw = _encode_event(77)
        s.sendto(raw, ("127.0.0.1", port))
        time.sleep(0.05)
        fwd._read_events()
        m = msgpack.unpackb(parent.recv(65536), raw=False)
        assert m == {'t': sf.MSG_STOP_EVENT, 'raw': raw, 'rx_wall_us': 123_456}
        assert fwd._hold.events_rx == 1
    finally:
        s.close(), rx.close(), parent.close()


# ── (i) audit fixes: the mixed-frame path never re-sends what on_frame withheld ────────────────────
def _flat_frame(stamp_us, legs=5.0, hand=5.0, nk=3):
    """A scheduled 3-Knot frame, every axis at rest at the given positions (Legs 0..5, Hand 6)."""
    sp = gen.Setpoint()
    pos = (legs,) * 6 + (hand,)
    for k in range(nk):
        setattr(sp, "u%d" % k, pos)
    sp.flags = sh.FLAGS_FULL
    sp.frame_knots = nk
    sp.committed_knots = nk
    sp.t_origin_us = int(stamp_us)
    return sp


def _legs_state_stop_no_curve(lg, now):
    lg.on_group_state({'group': 0, 'phase': 'stop', 'snap_wall_us': now, 'latched': False}, now)



def test_i_mixed_frame_does_not_resend_a_withheld_frame_legs_unknown_hand_held():
    """The auditor's reproduction: Legs stopped by group_state with no curve, a Hand REFUSAL (hold with a
    final), an emitter frame with Legs at 5.0: on_frame withholds it and the same wake's tick must not
    send it either."""
    lg = sh.HoldLogic()
    now = 1_000_000
    _legs_state_stop_no_curve(lg, now)
    lg.on_event(_rec(1, 1, gen.StopEventKind.TENT_REFUSAL_STOP, final=4.0, entry_us=now), now)
    assert lg.hold[1] and lg.stop[0] is not None and lg.stop[0].final_p is None
    fr = _flat_frame(now + 25_000, legs=5.0, hand=5.0)
    assert lg.on_frame(fr, now + 20_000) is None
    out = lg.tick(now + 21_000)
    assert out is None or all(out.u0[i] != 5.0 for i in range(6)), out.u0


def test_i_mixed_frame_symmetric_hand_unknown_legs_held():
    lg = sh.HoldLogic()
    now = 1_000_000
    lg.on_group_state({'group': 1, 'phase': 'stop', 'snap_wall_us': now, 'latched': False}, now)
    z = (0.0,) * 7
    rec = _rec(1, 0, gen.StopEventKind.TENT_REFUSAL_STOP, final=0.0, entry_us=now)
    rec = rec.__class__(**{**rec.__dict__, 'final_p': (3.0,) * 6 + (0.0,), 'entry_p': (3.0,) * 6 + (0.0,)})
    lg.on_event(rec, now)
    assert lg.hold[0] and lg.stop[1] is not None and lg.stop[1].final_p is None
    fr = _flat_frame(now + 25_000, legs=5.0, hand=5.0)
    assert lg.on_frame(fr, now + 20_000) is None
    out = lg.tick(now + 21_000)
    assert out is None or out.u0[6] != 5.0, out.u0


def test_i_mixed_frame_prediction_window_does_not_send_moving_knots():
    """Hand held, Legs inside the PREDICT_HOLD window (predicted stop, final not yet usable)."""
    lg = sh.HoldLogic()
    base = 1_000_000
    last = _flat_frame(base, legs=5.0, hand=5.0)
    lg.on_frame(last, base)                       # forwarded: the prediction basis (Legs runs out at ...)
    t_exh = base + sh.sc.group_exhaust_us(0, 3)
    now = t_exh + 1_000                           # inside [entry, entry + PREDICT_HOLD_US)
    lg.on_event(_rec(1, 1, gen.StopEventKind.TENT_REFUSAL_STOP, final=4.0, entry_us=now), now)
    assert lg.hold[1]
    fr = _flat_frame(now + 25_000, legs=9.0, hand=5.0)     # Legs would jump: discontinuous with the stop
    r = lg.on_frame(fr, now)
    out = lg.tick(now + 500)
    for o in (r, out):
        assert o is None or all(o.u0[i] != 9.0 for i in range(6)), o.u0


# ── (j) a withheld-but-unknown-final group is reported active ───────────────────────────────────────
def test_j_pending_group_is_hold_active_and_pending():
    lg = sh.HoldLogic()
    now = 1_000_000
    _legs_state_stop_no_curve(lg, now)
    assert lg.on_frame(_flat_frame(now + 25_000), now + 10_000) is None       # withheld: final unknown
    st = lg.stats()
    assert st['hold_active'] == [True, False] and st['hold_pending'] == [True, False]
    # once a hold with a final exists the group is active and no longer pending
    lg.on_event(_rec(1, 0, gen.StopEventKind.C2_STOP, final=0.0, entry_us=now), now + 20_000)
    st = lg.stats()
    assert st['hold_active'][0] is True and st['hold_pending'][0] is False


def test_j_a_stop_with_no_final_marks_the_group_pending_at_once():
    """group_state phase 'stop' without final_p used to leave the group invisible (no hold_active, the
    Attempt keeps running) until a frame happened to be withheld."""
    lg = sh.HoldLogic()
    now = 1_000_000
    _legs_state_stop_no_curve(lg, now)
    assert lg.pending[0] and not lg.hold[0]
    st = lg.stats()
    assert st['hold_active'] == [True, False] and st['hold_pending'] == [True, False]


# ── (k) a hold_clear drops everything stale; state learnt before it is ignored after it ────────────
def test_k_hold_clear_drops_non_held_stop_and_pending_unconditionally():
    lg = sh.HoldLogic()
    now = 1_000_000
    _legs_state_stop_no_curve(lg, now)
    lg.on_frame(_flat_frame(now + 25_000), now + 10_000)
    assert lg.pending[0] and lg.stop[0] is not None
    # state learnt AFTER the clear instant (known_us >= arm) must still go
    lg.hold_clear(now - 500, now + 100_000)
    assert lg.stop[0] is None and not lg.pending[0]
    out = lg.on_frame(_flat_frame(now + 150_000), now + 140_000)
    assert out is not None and not any(lg.stats()['hold_active'])


def test_k_late_group_state_or_event_for_a_pre_clear_stop_is_ignored():
    lg = sh.HoldLogic()
    t0 = 1_000_000
    lg.hold_clear(t0, t0 + 1_000)
    lg.on_group_state({'group': 0, 'phase': 'stop', 'snap_wall_us': t0 + 300_000, 'sr_entry_wall_us': t0 - 50_000,
                       'latched_any': False}, t0 + 300_000)
    assert lg.stop[0] is None
    lg.on_event(_rec(1, 1, gen.StopEventKind.C2_STOP, final=4.0, entry_us=t0 - 50_000), t0 + 300_000)
    assert lg.stop[1] is None and not lg.hold[1] and lg.events_preclear == 2
    # a stop that begins after the clear instant still counts, and a hold begun after it survives a clear
    lg.on_event(_rec(2, 1, gen.StopEventKind.TENT_REFUSAL_STOP, final=4.0, entry_us=t0 + 400_000), t0 + 401_000)
    assert lg.hold[1]
    lg.hold_clear(t0 + 100, t0 + 500_000)       # stale/older edge: idempotent, nothing released
    assert lg.hold[1]


# ── (l) a bridge reboot restarts ev_seq: the new epoch's events are acted on ───────────────────────
def test_l_reboot_epoch_events_are_not_discarded_as_stale():
    lg = sh.HoldLogic()
    for s in (5, 6, 7):
        lg.on_event(_rec(s, 1, gen.StopEventKind.C2_STOP, final=1.0, entry_us=s), 1_000 * s)
    assert lg._last_ev_seq[1] == 7
    lg.on_event(_rec(1, 1, gen.StopEventKind.C2_STOP, final=2.0, entry_us=10_000), 20_000)   # reboot
    assert lg.events_stale == 0 and lg.epochs == 1 and lg._last_ev_seq[1] == 1
    assert lg.stop[1].final_p[6] == 2.0
    lg.on_event(_rec(2, 1, gen.StopEventKind.C2_STOP, final=3.0, entry_us=11_000), 21_000)
    assert lg.stop[1].final_p[6] == 3.0 and lg.events_stale == 0


# ── (m) non-finite event content is a stop with an unknown final ───────────────────────────────────
@pytest.mark.parametrize("field", ("final_p", "entry_p", "entry_v", "entry_a", "stop_d_s"))
@pytest.mark.parametrize("bad", (float("nan"), float("inf")))
def test_m_non_finite_event_is_never_held_at_nan(field, bad):
    import dataclasses
    lg = sh.HoldLogic()
    rec = _rec(1, 1, gen.StopEventKind.TENT_REFUSAL_STOP, final=4.0, entry_us=1_000)
    val = bad if field == "stop_d_s" else (0.0,) * 6 + (bad,)
    rec = dataclasses.replace(rec, **{field: val})
    lg.on_event(rec, 2_000)
    assert not lg.hold[1] and lg.pending[1] and lg.events_nonfinite == 1
    assert lg.stats()['hold_events_nonfinite'] == 1 and lg.stats()['hold_active'][1] is True
    assert lg.on_frame(_flat_frame(10_000), 3_000) is None
    out = lg.tick(60_000)
    assert out is None or sh.finite_frame(out)


def test_m_a_held_group_keeps_its_final_over_a_non_finite_event_and_no_nan_frame_is_sent():
    import dataclasses
    lg = sh.HoldLogic()
    lg.on_event(_rec(1, 1, gen.StopEventKind.TENT_REFUSAL_STOP, final=4.0, entry_us=1_000), 2_000)
    bad = dataclasses.replace(_rec(2, 1, gen.StopEventKind.TENT_REFUSAL_STOP, final=4.0, entry_us=1_500),
                              final_p=(0.0,) * 6 + (float("nan"),))
    lg.on_event(bad, 3_000)
    assert lg.hold[1] and lg.hold_final[1][6] == 4.0
    nan_frame = _flat_frame(5_000, hand=float("nan"))
    with pytest.raises(ValueError):
        lg._sent(nan_frame, 5_000, hold=True)
    assert lg.last_sent is None


def test_n_the_single_send_place_refuses_a_non_finite_frame(tmp_path):
    sf, fwd, parent, rx, port = _forwarder(tmp_path)
    try:
        before = fwd.forwarded_total
        assert fwd._send_sp(_flat_frame(10_000, hand=float("nan"))) is False
        assert fwd.nonfinite_frames_total == 1 and fwd.forwarded_total == before
        assert fwd._send_sp(_flat_frame(10_000)) is True
    finally:
        parent.close()
        rx.close()



# ── (n) the firmware drops a frame declaring committed_knots > 4: no hold frame may ──────────────────
@pytest.mark.parametrize('depth,expect', [(3, 3), (4, 4), (5, 4), (7, 4)])
def test_n_a_hold_frame_declares_min_depth_and_the_firmware_cap(depth, expect):
    lg = sh.HoldLogic()
    now = 1_000_000
    lg.on_event(_rec(1, 1, gen.StopEventKind.TENT_REFUSAL_STOP, final=4.0, entry_us=now), now)
    lg.on_event(_rec(2, 0, gen.StopEventKind.TENT_REFUSAL_STOP, final=0.0, entry_us=now), now)
    assert lg.hold[0] and lg.hold[1]
    src = _flat_frame(now + 5_000, nk=depth)
    src.committed_knots = min(depth, 4)
    lg.last_emitter, lg.last_emitter_us = src, now
    lg.last_sent, lg.last_send_us = src, now
    out = lg.tick(now + 30_000)
    assert out is not None and int(out.frame_knots) == depth
    assert int(out.committed_knots) == expect <= sh.COMMITTED_KNOTS_ACCEPT_MAX


def test_n_the_send_gate_refuses_an_overcommitted_frame():
    lg = sh.HoldLogic()
    fr = _flat_frame(1_000_000, nk=7)
    fr.committed_knots = 7
    assert not sh.committed_ok(fr)
    fr.committed_knots = 4
    assert sh.committed_ok(fr)
    lg.last_sent = fr
    bad = _flat_frame(1_000_000, nk=7)
    bad.committed_knots = 7
    with pytest.raises(ValueError):
        lg._sent(bad, 1_000_000, hold=True)


def test_n_the_cap_is_the_config_validations_maximum():
    sys.path.insert(0, os.path.join(_REPO, "config"))
    import generate_config as gc
    assert max(gc.COMMITTED_KNOTS_ALLOWED) == sh.COMMITTED_KNOTS_ACCEPT_MAX


# ── (o) a RESUME is information only ────────────────────────────────────────────────────────────────
def test_o_a_resume_with_no_hold_active_changes_nothing_but_the_stop_record():
    """The firmware now also emits RESUME on the arm-edge restart paths: one arriving with no hold
    active must not raise any flag, and one arriving while a group is pending (frames withheld, final
    unknown) must not clear the pending state."""
    lg = sh.HoldLogic()
    lg.on_event(_rec(1, 1, gen.StopEventKind.RESUME), 1_000)
    assert not any(lg.hold.values()) and not any(lg.pending.values()) and lg.stats()['hold_active'] == [False, False]
    now = 1_000_000
    _legs_state_stop_no_curve(lg, now)
    assert lg.pending[0]
    lg.on_event(_rec(2, 0, gen.StopEventKind.RESUME), now + 1_000)
    assert lg.pending[0] and lg.stop[0] is not None and lg.stats()['hold_active'][0] is True
    assert lg.on_frame(_flat_frame(now + 25_000), now + 10_000) is None      # still withheld


# ── (p) the arm (enable) edge releases every hold; a stop from before it is never held ──────────────
# Bench 2026-12-05 (FEAT-73, FW 56): the firmware's disarm-edge C2_STOP (entry 137-147 ms after the
# bridge's DISARMED) landed AFTER the bridge's hold_clear cutoff (two disarmed heartbeats, 115-289 ms) in
# 7 of 70 disarms. HoldLogic kept that stop; at the NEXT arm the probe's first frame (Hand at 0.30) failed
# R2 against it and the forwarder streamed hold frames at the old final, so the firmware slewed the armed
# Hand 0.30 -> 2.376 rev at 1 rev/s (cells 65, 68, 69). Timings below are race_repro.py's (unit2-A).
_DIS = 10_000_000                  # the bridge's DISARMED, host wall us
_STOP_ENTRY = _DIS + 144_000       # the disarm-edge C2_STOP entry (bench +137..+147 ms)
_CUTOFF_EARLY = _DIS + 139_000     # the hold_clear cutoff BEFORE that entry (the race)
_ARM = _DIS + 4_000_000            # the next cell's arm, ~4 s later


def _rec_at(seq, group, kind, final, entry_us):
    """_rec with the final on the group's own axes (Legs 0..5 or Hand 6)."""
    z = (0.0,) * 7
    fp = (0.0,) * 6 + (final,) if group == 1 else (final,) * 6 + (0.0,)
    import dataclasses
    return dataclasses.replace(_rec(seq, group, kind, entry_us=entry_us), entry_p=fp, final_p=fp, entry_v=z)


def _producer_frame(stamp_us, legs=0.0, hand=0.30):
    sp = _flat_frame(stamp_us, legs=legs, hand=hand, nk=7)
    sp.committed_knots = 4
    return sp


def _enabled_forwarder(tmp_path, clock):
    sf, fwd, parent, rx, port = _forwarder(tmp_path, wall_us=lambda: clock['t'])
    fwd._pump = types.SimpleNamespace(reset=lambda: None)
    return sf, fwd, parent, rx


@pytest.mark.parametrize("group,final", [(1, 2.376), (1, 7.224), (0, 4.0)])
def test_p_a_disarm_edge_stop_after_the_clear_never_holds_the_next_arm(tmp_path, group, final):
    """The bench race through the forwarder's own ENABLE handler: the producer's 0.30 goes out, no hold."""
    clock = {'t': _STOP_ENTRY + 3_000}
    sf, fwd, parent, rx = _enabled_forwarder(tmp_path, clock)
    try:
        lg = fwd._hold
        lg.hold_clear(_CUTOFF_EARLY, _CUTOFF_EARLY + 1_000)
        lg.on_event(_rec_at(10, group, gen.StopEventKind.C2_STOP, final, _STOP_ENTRY), _STOP_ENTRY + 3_000)
        assert lg.stop[group] is not None             # the bench state: the stop outlived the clear
        clock['t'] = _ARM
        fwd._handle({'t': sf.MSG_ENABLE})
        assert fwd._enabled
        assert lg.tick(_ARM + 1_000) is None           # no hold frame opens the armed period
        sp = _producer_frame(_ARM + 5_000)
        out = lg.on_frame(sp, _ARM + 2_000)
        assert out is sp, "the producer's first frame must go out unchanged"
        assert out.u0[6] == pytest.approx(0.30) and out.u0[0] == pytest.approx(0.0)
        assert not any(lg.hold.values()) and lg.hold_frames == 0
        assert lg.stats()['hold_active'] == [False, False]
    finally:
        parent.close()
        rx.close()


@pytest.mark.parametrize("group", (0, 1))
def test_p_a_delayed_or_duplicated_pre_arm_stop_arriving_after_the_enable_is_ignored(tmp_path, group):
    """The same stop delayed on the event socket past the enable (first copy, then a repeat copy, then a
    late heartbeat group_state for it): its entry precedes the enable edge, so it is over."""
    clock = {'t': _ARM}
    sf, fwd, parent, rx = _enabled_forwarder(tmp_path, clock)
    try:
        lg = fwd._hold
        lg.hold_clear(_CUTOFF_EARLY, _CUTOFF_EARLY + 1_000)
        fwd._handle({'t': sf.MSG_ENABLE})
        lg.on_event(_rec_at(10, group, gen.StopEventKind.C2_STOP, 2.376, _STOP_ENTRY), _ARM + 3_000)
        lg.on_event(_rec_at(10, group, gen.StopEventKind.C2_STOP, 2.376, _STOP_ENTRY), _ARM + 5_000)
        lg.on_event(_rec_at(11, group, gen.StopEventKind.REFUSAL, 2.376, _STOP_ENTRY), _ARM + 6_000)
        lg.on_group_state({'group': group, 'phase': 'stop', 'snap_wall_us': _ARM + 50_000,
                           'sr_entry_wall_us': _STOP_ENTRY, 'latched_any': False}, _ARM + 60_000)
        assert lg.stop[group] is None and not lg.pending[group] and not lg.hold[group]
        sp = _producer_frame(_ARM + 30_000)
        assert lg.on_frame(sp, _ARM + 25_000) is sp
        assert lg.stats()['hold_active'] == [False, False]
    finally:
        parent.close()
        rx.close()


@pytest.mark.parametrize("group,final", [(1, 7.224), (0, 4.0)])
def test_p_a_stall_stop_inside_the_armed_period_is_still_held_until_the_disarm(tmp_path, group, final):
    """The legitimate case the release must not weaken: a stall STOP whose entry lies after the enable
    edge (here 2 ms after it, the tightest a real stop can be, and again mid-period) is held, every
    frame of the armed period is a hold frame at its final, and the hold survives the DISABLE (nothing is
    sent while disabled) until the next enable or a hold_clear past it."""
    clock = {'t': _ARM}
    sf, fwd, parent, rx = _enabled_forwarder(tmp_path, clock)
    try:
        lg = fwd._hold
        fwd._handle({'t': sf.MSG_ENABLE})
        # a refusal whose entry is just after the enable edge: held at once
        lg.on_event(_rec_at(20, group, gen.StopEventKind.REFUSAL, final, _ARM + 2_000), _ARM + 4_000)
        assert lg.hold[group] and lg.hold_final[group][6 if group else 0] == pytest.approx(final)
        moving = _producer_frame(_ARM + 30_000, legs=1.0, hand=9.0)
        out = lg.on_frame(moving, _ARM + 25_000)
        ax = 6 if group else 0
        assert out is not None and out.u0[ax] == pytest.approx(final) and out.v0[ax] == 0.0
        # a stall C2_STOP mid-period, its event arriving 1 ms before the DISABLE: the hold takes its final
        t_stop = _ARM + 1_500_000
        lg.on_event(_rec_at(21, group, gen.StopEventKind.C2_STOP, final + 0.5, t_stop), t_stop + 3_000)
        out = lg.on_frame(_producer_frame(t_stop + 30_000, legs=1.0, hand=9.0), t_stop + 25_000)
        assert out is not None and out.u0[ax] == pytest.approx(final + 0.5)
        n_hold = lg.hold_frames
        assert n_hold >= 2
        clock['t'] = t_stop + 4_000
        fwd._handle({'t': sf.MSG_DISABLE})
        assert lg.hold[group] and lg.stats()['hold_active'][group]
        lg.hold_clear(_ARM - 1_000, t_stop + 200_000)   # a stale clear (cutoff before the hold): no release
        assert lg.hold[group]
    finally:
        parent.close()
        rx.close()


def test_p_without_an_enable_a_hold_is_kept_and_without_a_stop_frames_pass():
    """HoldLogic alone (no enable edge): the pre-existing rules stand. A stop with an entry after the
    newest clear still holds the next frame; a stop before the clear is ignored."""
    lg = sh.HoldLogic()
    lg.hold_clear(_CUTOFF_EARLY, _CUTOFF_EARLY + 1_000)
    lg.on_event(_rec_at(10, 1, gen.StopEventKind.C2_STOP, 2.376, _CUTOFF_EARLY - 5_000), _STOP_ENTRY)
    assert lg.stop[1] is None and lg.events_preclear == 1
    lg.on_event(_rec_at(11, 1, gen.StopEventKind.C2_STOP, 2.376, _STOP_ENTRY), _STOP_ENTRY + 3_000)
    out = lg.on_frame(_producer_frame(_STOP_ENTRY + 30_000), _STOP_ENTRY + 25_000)
    assert lg.hold[1] and out is not None and out.u0[6] == pytest.approx(2.376)
