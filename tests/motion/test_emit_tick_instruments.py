"""Emitter tick instruments (2026-12-11): the timing arithmetic of
``jugglebot.emit_tick_instruments`` with an injected clock and fake counters.
Parallel-safe: no ports, no wall-clock assertions."""

from __future__ import annotations

import os

from jugglebot import emit_tick_instruments as eti


class _Clock:
    def __init__(self, t=0.0):
        self.t = t

    def __call__(self):
        return self.t


def _make(tmp_path, clock, slow_ms=20.0):
    path = tmp_path / 'schedstat'
    path.write_text('0 0 0\n')
    ti = eti.EmitTickInstruments(schedstat_path=str(path), clock=clock,
                                 slow_ms=slow_ms)
    assert ti.open_thread()
    return ti, path


def _set_sched(path, run_delay_ns):
    path.write_text('%d %d 7\n' % (123, run_delay_ns))


def test_fields_and_deltas(tmp_path, monkeypatch):
    clk = _Clock()
    ti, path = _make(tmp_path, clk)
    counters = {'v': 10, 'i': 20}
    monkeypatch.setattr(eti, '_rusage_thread', lambda: (counters['v'], counters['i']))
    ti._has_rusage = True
    # tick 1 (primes the "end of previous tick" sample)
    _set_sched(path, 1_000_000)
    ti.begin(1.000, 1.000)
    clk.t = 1.001
    ti.end()
    # sleep: 0.5 ms of run delay, 1 voluntary switch
    _set_sched(path, 1_500_000)
    counters['v'] += 1
    # tick 2: wakes 2 ms late, lock wait 3 ms, send at +10 ms, 4 ms after the send
    ti.begin(1.025, 1.027)
    ti.t_lock0, ti.t_lock1 = 1.0275, 1.0305
    ti.t_pre_send, ti.t_post_send = 1.037, 1.0372
    _set_sched(path, 9_500_000)          # +8 ms of run delay inside the tick
    counters['i'] += 5
    clk.t = 1.0412
    ti.end()
    w = ti.drain_window()
    assert abs(w[eti.W_LATE] - 2.0) < 1e-6
    assert abs(w[eti.W_LOCK] - 3.0) < 1e-6
    assert abs(w[eti.W_W2S] - 10.0) < 1e-6
    assert abs(w[eti.W_S2E] - 4.0) < 1e-6
    assert abs(w[eti.W_TOTAL] - 14.2) < 1e-6
    assert abs(w[eti.W_RD_TICK] - 8.0) < 1e-6
    assert abs(w[eti.W_RD_SLEEP] - 0.5) < 1e-6
    assert w[eti.W_ICS_TICK] == 5 and w[eti.W_VCS_TICK] == 0
    assert w[eti.W_TICKS] == 2
    # late 2 + total 14.2 = 16.2 ms: under the 20 ms slow threshold
    assert ti.drain_slow() == []
    ti.close()


def test_slow_tick_recorded_with_sleep_and_tick_split(tmp_path, monkeypatch):
    clk = _Clock()
    ti, path = _make(tmp_path, clk)
    c = {'v': 0, 'i': 0}
    monkeypatch.setattr(eti, '_rusage_thread', lambda: (c['v'], c['i']))
    ti._has_rusage = True
    ti.begin(2.0, 2.0)
    clk.t = 2.0005
    ti.end()
    c['i'] += 2                       # two involuntary switches while asleep
    _set_sched(path, 6_000_000)       # 6 ms run delay while asleep
    ti.begin(2.025, 2.025)            # on time
    ti.t_lock0 = ti.t_lock1 = 2.025
    ti.t_pre_send = 2.0252
    ti.t_post_send = 2.0253
    c['v'] += 1                       # a voluntary switch inside the tick
    clk.t = 2.060                     # 35 ms tick
    ti.end()
    slow = ti.drain_slow()
    assert len(slow) == 1
    r = slow[0]
    assert abs(r.total_ms - 35.0) < 1e-6 and abs(r.s2e_ms - 34.7) < 1e-6
    assert r.vcs_tick == 1 and r.ics_tick == 0
    assert r.ics_sleep == 2 and abs(r.rd_sleep_ms - 6.0) < 1e-6
    assert ti.drain_slow() == []      # drained


def test_tick_without_a_send_reports_zero_send_splits(tmp_path):
    clk = _Clock()
    ti, _ = _make(tmp_path, clk)
    ti.begin(3.0, 3.0001)
    clk.t = 3.0004
    ti.end()
    w = ti.drain_window()
    assert w[eti.W_W2S] == 0.0 and w[eti.W_S2E] == 0.0 and w[eti.W_LOCK] == 0.0
    assert abs(w[eti.W_TOTAL] - 0.3) < 1e-6


def test_window_resets_and_queue_is_bounded(tmp_path):
    clk = _Clock()
    ti, _ = _make(tmp_path, clk, slow_ms=1.0)
    for i in range(eti.SLOW_QUEUE_LEN + 5):
        ti.begin(float(i), float(i))
        clk.t = i + 0.010
        ti.end()
    assert len(ti.drain_slow()) == eti.SLOW_QUEUE_LEN
    assert ti.slow_dropped == 5 and ti.slow_total == eti.SLOW_QUEUE_LEN + 5
    assert ti.drain_window()[eti.W_TICKS] == eti.SLOW_QUEUE_LEN + 5
    assert ti.drain_window()[eti.W_TICKS] == 0


def test_missing_schedstat_degrades_to_zero_not_an_error(tmp_path):
    ti = eti.EmitTickInstruments(schedstat_path=str(tmp_path / 'nope'))
    assert ti.open_thread() is False
    ti.begin(1.0, 1.0)
    ti.end()                            # must not raise
    assert ti.drain_window()[eti.W_RD_TICK] == 0.0


def test_real_thread_schedstat_is_readable_and_monotonic():
    ti = eti.EmitTickInstruments()
    if not os.path.exists(eti.SCHEDSTAT_PATH):
        return                          # not Linux with schedstat: nothing to pin
    assert ti.open_thread()
    a = ti._sample()[0]
    sum(i * i for i in range(20000))
    b = ti._sample()[0]
    assert b >= a >= 0
    ti.close()


def test_formatters_carry_every_field(tmp_path):
    clk = _Clock()
    ti, _ = _make(tmp_path, clk, slow_ms=1.0)
    ti.begin(1.0, 1.003)
    ti.t_lock0, ti.t_lock1 = 1.003, 1.004
    ti.t_pre_send = ti.t_post_send = 1.006
    clk.t = 1.02
    ti.end()
    line = eti.format_slow(eti.worst(ti.drain_slow()), 1, 1796000000.5)
    for key in ('EMIT_SLOW_TICK', 'wake_epoch=1796000000.500', 'late_ms=3.0',
                'lock_ms=1.0', 'wake_to_send_ms=3.0', 'send_to_end_ms=14.0',
                'total_ms=17.0', 'run_delay_tick_ms=', 'run_delay_sleep_ms=',
                'vcs_tick=', 'ics_tick=', 'vcs_sleep=', 'ics_sleep=',
                'slow_in_window=1'):
        assert key in line, (key, line)
    assert 'plan_lock wait' in eti.format_window([0.0] * 10)
