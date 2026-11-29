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
    lg = sh.HoldLogic()
    lg.on_event(_rec(6, 1, gen.StopEventKind.C2_STOP, final=3.0), 1_000)
    lg.on_event(_rec(5, 1, gen.StopEventKind.RESUME), 1_200)       # edge 5's late copy
    assert lg.stop[1] is not None and lg.events_stale == 1


def test_e_without_hold_clear_or_group_state_a_hold_is_never_released():
    """The bridge (stream_forwarder flag on) sends hold_clear only at a CONFIRMED arm edge
    (teensy_bridge_node._fwd_hold_on_heartbeat) and group_state 'stop' only for a STOP record no event
    covered. Without them the forwarder's safe behaviour is: a stop that holds stays held for ever -- not by
    ticking time, not by RESUME events, duplicates, or a later (different) stop event -- and the hold
    frames keep their 25 ms cadence. The only release is hold_clear."""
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
