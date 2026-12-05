"""BUG-129: the stall watchdog (``jugglebot/stall_watchdog.py``) dumps every
Python thread's stack while a stall is in progress and reports it once.

The stall driver is ``ctypes.PyDLL(None).usleep``: a ``PyDLL`` call does NOT
release the GIL, so it freezes every Python thread of the process for exactly
the requested time, the signature of the 2026-11-22 bridge freeze (every
thread stopped, the kernel kept buffering UDP). Confirmed by probe 2026-11-23
on the Jetson (Python 3.8 and 3.11): a 300 ms hold against a 100 ms timeout
yields one dump naming ``_hold_gil`` in the holder thread.

Margins are wide on purpose (300 ms stall vs 100 ms timeout, reports polled
for up to 5 s) so the tests hold on a loaded box; a load-induced extra dump
is tolerated, never required.
"""
from __future__ import annotations

import ctypes
import faulthandler
import os
import tempfile
import threading
import time

import pytest

from jugglebot.stall_watchdog import StallWatchdog, measure_rearm_cost

_LIBC = ctypes.PyDLL(None)


def _hold_gil(ms: int) -> None:
    _LIBC.usleep(int(ms * 1000))


def _wait(pred, timeout_s=5.0):
    t_end = time.monotonic() + timeout_s
    while time.monotonic() < t_end:
        if pred():
            return True
        time.sleep(0.02)
    return False


@pytest.fixture
def warns():
    return []


def _wd(tmp_path, warns, **kw):
    kw.setdefault('timeout_s', 0.10)
    kw.setdefault('period_s', 0.03)
    kw.setdefault('names_every', 1)
    return StallWatchdog(str(tmp_path), 'unit', log_warn=warns.append, **kw)


def test_gil_held_stall_is_dumped_mid_stall_and_named(tmp_path, warns):
    """The holder stalls only after a watchdog tick has recorded its name: the
    module names threads alive BEFORE a stall. Started straight into the stall,
    the holder could take the GIL before any tick saw it alive, and under box load
    another thread (xdist's IO thread) could take the GIL when it let go, so the
    holder exited unnamed (BUG-143, 2026-11-25, load average 15 to 18)."""
    wd = _wd(tmp_path, warns).start()
    try:
        go = threading.Event()

        def _named_then_hold():
            go.wait(5.0)
            _hold_gil(300)

        holder = threading.Thread(target=_named_then_hold, name='gil_holder')
        time.sleep(0.1)
        holder.start()
        assert _wait(lambda: wd._names.get(holder.ident) == 'gil_holder'), 'never named'
        go.set()
        holder.join()
        assert _wait(lambda: wd.reports), warns
        text = open(wd.reports[0]).read()
        # The holder thread's frame is in the dump, and its id maps to its name.
        assert '_hold_gil' in text
        assert 'gil_holder' in text
        assert 'Thread 0x' in text
        assert warns and 'stall watchdog: unit stalled' in warns[0]
        assert wd.reports[0] in warns[0]
    finally:
        wd.stop()


def test_no_stall_no_dump(tmp_path, warns):
    wd = _wd(tmp_path, warns).start()
    try:
        time.sleep(0.4)
        wd.tick()
    finally:
        wd.stop()
    assert wd.stalls == 0 and wd.reports == [] and warns == []
    assert os.listdir(str(tmp_path)) == []


def test_watched_loop_stall_alone_is_dumped(tmp_path, warns):
    """The process runs, only the watched loop is stuck: re-arm stops, the timer fires."""
    stuck = {'age': None}
    wd = _wd(tmp_path, warns, heartbeat=lambda: stuck['age']).start()
    try:
        time.sleep(0.1)
        stuck['age'] = 1.0           # the loop reports a 1 s old tick from now on
        assert _wait(lambda: wd.reports), warns
        assert 'largest gap 1000.0 ms' in warns[0]
    finally:
        wd.stop()


def test_report_cap_still_warns(tmp_path, warns):
    wd = _wd(tmp_path, warns, max_reports=0).start()
    try:
        time.sleep(0.05)
        _hold_gil(250)
        assert _wait(lambda: wd.stalls >= 1), warns
    finally:
        wd.stop()
    assert wd.reports == [] and os.listdir(str(tmp_path)) == []
    assert 'stack capture skipped: cap of 0 reports' in warns[0]


def test_stop_is_idempotent_and_disarms(tmp_path, warns):
    wd = _wd(tmp_path, warns).start()
    wd.stop()
    wd.stop()
    assert not wd.running
    # Disarmed: a stall after stop() must not write to the (closed) file. If the
    # timer were still armed it would write into a closed fd; nothing must happen.
    _hold_gil(200)
    assert wd.stalls == 0 and os.listdir(str(tmp_path)) == []


def test_rejects_timeout_not_above_two_periods(tmp_path):
    with pytest.raises(ValueError):
        StallWatchdog(str(tmp_path), 'unit', timeout_s=0.1, period_s=0.05)


def test_measure_rearm_cost_leaves_timer_cancelled():
    cost = measure_rearm_cost(n=50)
    assert cost > 0.0
    # cancel is safe to repeat; nothing armed is left behind for other tests
    faulthandler.cancel_dump_traceback_later()


def test_raising_heartbeat_still_rearms_and_logs_once(tmp_path, warns):
    def boom():
        raise AttributeError('_sp_thread')
    wd = _wd(tmp_path, warns, heartbeat=boom, period_s=10.0, timeout_s=30.0).start()
    arms = []
    wd._arm = lambda: arms.append(1)        # the background thread ticks every 10 s: not during this test
    try:
        for _ in range(5):
            wd.tick()                       # must not raise
    finally:
        wd.stop()
    assert len(arms) == 5                   # re-armed every tick despite the raise
    assert len(warns) == 1 and 'heartbeat raised' in warns[0]
    assert wd.stalls == 0


# ── 2026-11-29: a 30 ms timeout really catches 30-35 ms stalls ───────────────
def test_period_is_derived_from_the_timeout_and_default_is_unchanged(tmp_path):
    from jugglebot.stall_watchdog import derive_period_s
    assert derive_period_s(0.15) == 0.05          # the shipped default, byte-identical
    assert derive_period_s(0.2) == 0.05
    assert derive_period_s(0.03) == pytest.approx(0.005)
    wd = StallWatchdog(str(tmp_path), 'unit')
    assert (wd.timeout_s, wd.period_s) == (0.15, 0.05)
    wd = StallWatchdog(str(tmp_path), 'unit', timeout_s=0.03)
    assert wd.period_s == pytest.approx(0.005)


def test_default_report_cap_is_generous():
    from jugglebot.stall_watchdog import DEFAULT_MAX_REPORTS
    assert DEFAULT_MAX_REPORTS == 200


def test_rewind_empties_the_tmpfs_file_so_repeated_dumps_cannot_grow_it(tmp_path, warns):
    wd = _wd(tmp_path, warns)
    wd._file = __import__('tempfile').TemporaryFile(mode='w+b')
    wd._file.write(b'x' * 4096)
    wd._file.flush()
    wd._reported, wd._pending = 4096, 4096
    wd._rewind()
    assert os.fstat(wd._file.fileno()).st_size == 0
    assert (wd._reported, wd._pending) == (0, -1)
    os.write(wd._file.fileno(), b'abc')           # next dump starts at offset 0
    assert os.pread(wd._file.fileno(), 10, 0) == b'abc'
    faulthandler.cancel_dump_traceback_later()    # _rewind re-arms the (unstarted) watchdog's timer
    wd._file.close()


def _max_rearm_interval_ms(loop_gap_ms, phase_ms, timeout_s=0.03, run_ms=600.0):
    """Largest spacing between re-arms (ms) for a watched loop that ticks every
    ``loop_gap_ms`` while the watchdog ticks every ``period_s`` (injected clock, manual
    ``tick()``, no threads, no wall clock). The heartbeat age is the time since the
    loop's last tick; ``tick()`` re-arms only while that age is at most one period."""
    clock = {'t': 0.0}
    wd = StallWatchdog(os.devnull, 'unit', timeout_s=timeout_s,
                       heartbeat=lambda: (clock['t'] % loop_gap_ms) * 1e-3,
                       clock=lambda: clock['t'] * 1e-3, names_every=10 ** 9)
    wd._file = tempfile.TemporaryFile()
    arms = []
    wd._arm = lambda: arms.append(clock['t'])
    try:
        step = wd.period_s * 1e3
        t = phase_ms
        while t < run_ms:
            clock['t'] = t
            wd.tick()
            t += step
    finally:
        wd._file.close()
    arms = arms[len(arms) // 4:]                    # steady state only
    return max(b - a for a, b in zip(arms, arms[1:]))


def test_normal_loop_gaps_never_let_the_30ms_timer_expire_deterministic():
    """Margin pinned on the injected clock (the old wall-clock half of this test failed
    under box load). The node's real normal max loop gap is ~16 ms. Re-arms happen only
    on watchdog ticks (every 5 ms) while the heartbeat age is <= 5 ms, so the spacing
    between them is at most gap + one period = 21 ms analytically (the grid simulation
    below reads 20 ms, a multiple of the tick). 30 ms timeout - 21 ms = 9 ms of margin
    (the ideal; 10 ms on the simulated grid)."""
    worst = max(_max_rearm_interval_ms(16.0, 0.013 + 0.37 * i) for i in range(14))
    assert worst <= 21.0 + 1e-6 < 30.0, worst
    assert worst >= 19.0 - 1e-6, worst              # the bound is tight, not vacuous


def test_the_true_false_dump_limit_is_loop_gap_plus_period_reaching_the_timeout():
    """Where it WOULD false-dump: with a normal loop gap of 26 ms the re-arms are 30 ms
    apart (the timeout), so the instrument fires on a healthy-but-slow loop; 31 ms
    analytically (gap + period). The limit is timeout - period = 25 ms of loop gap:
    24 ms still re-arms every 25 ms at worst."""
    ok = max(_max_rearm_interval_ms(24.0, 0.013 + 0.37 * i) for i in range(14))
    bad = max(_max_rearm_interval_ms(26.0, 0.013 + 0.37 * i) for i in range(14))
    assert ok < 30.0, ok
    assert bad >= 30.0 - 1e-6, bad                  # spacing reaches the timeout: it fires


def test_rewind_cancels_the_timer_before_truncating_and_rearms_after(tmp_path, warns, monkeypatch):
    """The timer IS armed when _report runs (the tick that first saw the dump re-armed
    it), so _rewind must cancel it before truncating and re-arm right after (inside
    its lock: the blind window is truncate+lseek on tmpfs, microseconds, not the
    report file's disk write that follows in _report)."""
    wd = _wd(tmp_path, warns)
    wd._file = tempfile.TemporaryFile(mode='w+b')
    wd._file.write(b'x' * 64)
    wd._file.flush()
    calls = []
    monkeypatch.setattr(faulthandler, 'cancel_dump_traceback_later',
                        lambda: calls.append(('cancel', os.fstat(wd._file.fileno()).st_size)))
    monkeypatch.setattr(faulthandler, 'dump_traceback_later',
                        lambda *a, **k: calls.append(('arm', os.fstat(wd._file.fileno()).st_size)))
    wd._rewind()
    assert calls == [('cancel', 64), ('arm', 0)]
    wd._file.close()


@pytest.mark.serial
def test_a_frozen_loop_produces_a_dump_at_a_30ms_timeout(tmp_path, warns):
    """Serial: wall-clock. The loop is frozen for 80 ms against a 30 ms timeout, so a
    box-load hiccup of tens of ms cannot hide the dump (50 ms of slack). The
    no-false-dump half is the deterministic pair above."""
    age = {'v': 0.001}
    wd = StallWatchdog(str(tmp_path), 'unit', timeout_s=0.03, heartbeat=lambda: age['v'],
                       log_warn=warns.append).start()
    try:
        time.sleep(0.1)
        age['v'] = 1.0
        time.sleep(0.08)
        age['v'] = 0.001
        assert _wait(lambda: wd.reports, timeout_s=3.0), warns
    finally:
        wd.stop()


@pytest.mark.serial
def test_30ms_timeout_dumps_a_40ms_gil_hold(tmp_path, warns):
    """Serial: wall-clock. A 40 ms GIL hold by another thread stops the watchdog's
    own thread; the C timer, armed at most one period before, runs out at 30 ms."""
    wd = StallWatchdog(str(tmp_path), 'unit', timeout_s=0.03, names_every=1,
                       log_warn=warns.append).start()
    try:
        time.sleep(0.1)
        _hold_gil(45)
        assert _wait(lambda: wd.reports, timeout_s=2.0), warns
    finally:
        wd.stop()


def test_capped_watchdog_skips_the_capture_and_still_warns(tmp_path, warns):
    """Once the cap is reached the faulthandler timer is cancelled (no stack capture
    for a report nobody keeps) and a stall is still counted and warned about, from
    the tick gap, with the gap and timeout. Fake clock: deterministic, no sleeps."""
    t = {'now': 100.0}
    wd = _wd(tmp_path, warns, max_reports=0, clock=lambda: t['now'])
    wd.tick()                                   # first tick: no gap yet
    assert warns == []
    t['now'] += 0.02                            # normal gap, under the 100 ms timeout
    wd.tick()
    assert warns == [] and wd.stalls == 0
    t['now'] += 0.35                            # a 350 ms stall
    wd.tick()
    assert wd.stalls == 1 and len(warns) == 1
    assert 'largest gap 350.0 ms' in warns[0] and 'timeout 100 ms' in warns[0]
    assert 'stack capture skipped: cap of 0 reports reached' in warns[0]
    assert wd._capped_cancelled and wd.reports == []
    assert os.listdir(str(tmp_path)) == []


def test_capped_heartbeat_stall_warns_once_per_stall(tmp_path, warns):
    t = {'now': 0.0}
    hb = {'age': None}
    wd = _wd(tmp_path, warns, max_reports=0, clock=lambda: t['now'],
             heartbeat=lambda: hb['age'])
    for age in (None, 0.01, 0.5, 0.6, 0.02, 0.7):   # two stuck episodes
        hb['age'] = age
        t['now'] += 0.03
        wd.tick()
    assert wd.stalls == 2 and len(warns) == 2
