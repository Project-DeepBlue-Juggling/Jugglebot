#!/usr/bin/env python3
"""teensy_bridge_node timer-callback cost and setpoint-thread stalls, offline (BUG-58 / FEAT-72).

Builds the REAL ``TeensyBridgeNode`` of this checkout under real Foxy rclpy, isolated:
``ROS_DOMAIN_ID=142`` + ``ROS_LOCALHOST_ONLY=1`` (asserted), its link client talks to the
tests' ``FakeTeensy`` on 127.0.0.1 ephemeral ports (never the can-bridge), disarmed, so no
:5557 SUB exists. Nothing is commanded and no hardware is touched. Only the
``jugglebot_interfaces`` messages come from an install (source one before running).

Modes
  direct   call every timer callback ``--n`` times; per callback thread CPU (median/p99/max),
           plus per-block CPU inside ``_publish_link_status``.
  spin     spin the node for ``--secs`` beside a setpoint-shaped thread (monotonic stamp,
           ``Event.wait(1 ms)``) that records every loop gap >= 4 ms; every timer callback and
           the executor's ``wait_for_ready_callbacks`` are wrapped to record thread CPU.
           Arms (prototypes by monkeypatch, never production):
             base       today's node
             null       ``_publish_link_status`` replaced by a no-op (upper bound of slimming it)
             nullall    every timer callback a no-op (timers and executor kept)
             merge100   the four 100 Hz drains (cone, wave, bb axis estimates, leg cmd executed)
                        on one 100 Hz timer, today's order
             mergerate  every default-group timer merged per period (one dispatcher per rate,
                        today's creation order); timers in other groups untouched
             single     SingleThreadedExecutor (comparison only; ruled out for production)
             mergeswitch  the REAL switch: the node built with ``bridge_merge_timers:=true``
                        (rclpy init args), no monkeypatch (FEAT-72 arm D)
           ``--switch-ms 1`` sets ``sys.setswitchinterval`` (FEAT-72 arm C); ``--load N`` adds N
           CPU-burner processes and is refused while a robot session is live
           (tools/lib/live_session.sh). ``--gc-freeze`` = the bridge's gc_freeze.
  summary  table over spin JSONs (``--glob``): stalls >= 20 / 30 ms, max, tick-locked share,
           wait-set rebuilds per second.

Motivating entry: logbook/2026-12-01-bridge-status-callback-not-the-stall.md. Smoke test of the
pure helpers: tests/sim/test_bridge_tick_profile.py (no rclpy needed at import).

usage (from the repo root):
  bash -c 'source /opt/ros/foxy/setup.bash && source ros_ws/install/setup.bash &&
           source ~/Desktop/PDJ_venv/venv/bin/activate && export ROS_DOMAIN_ID=142 ROS_LOCALHOST_ONLY=1 &&
           python tools/probes/bridge_tick_profile.py spin --arm base --secs 30 --gc-freeze --load 36'
  python tools/probes/bridge_tick_profile.py summary --glob 'temp/probes/bridge_tick_profile/*.json'
Outputs: temp/probes/bridge_tick_profile/<mode>_<arm>_<ts>.json
"""
from __future__ import annotations

import argparse
import bisect
import glob
import json
import os
import statistics
import subprocess
import sys
import threading
import time
from typing import Dict, List, Optional, Sequence, Tuple

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
OUT_DIR = os.path.join(ROOT, 'temp', 'probes', 'bridge_tick_profile')

ARMS = ('base', 'null', 'nullall', 'merge100', 'mergerate', 'single', 'mergeswitch')
#: The 100 Hz drains merged by the ``merge100`` arm, in today's creation order.
DRAINS_100HZ = ('_drain_cone_catch_events', '_drain_wave_record_events',
                '_publish_bb_axis_estimates', '_publish_leg_cmd_executed')
STALL_LOG_MS = 4.0
TICK_REF = ('_publish_bb_heartbeat', 'merged_10Hz')   # the 10 Hz tick in every arm


# ── pure helpers (tested without rclpy) ─────────────────────────

def stats_ms(xs: Sequence[float]) -> Optional[Dict[str, float]]:
    if not xs:
        return None
    s = sorted(xs)
    return dict(n=len(s), med=round(statistics.median(s), 3),
                p99=round(s[int(0.99 * (len(s) - 1))], 3), max=round(s[-1], 3))


def merge_plan(timers: Sequence[Tuple[str, int, bool]], arm: str) -> List[List[int]]:
    """Indices of the timers to merge, one list per new dispatcher, in today's order.

    ``timers`` = (callback name, period ns, in the node's default group) in creation order.
    """
    if arm == 'merge100':
        idx = [i for i, (n, p, d) in enumerate(timers) if d and n in DRAINS_100HZ]
        return [idx] if len(idx) > 1 else []
    if arm == 'mergerate':
        by: Dict[int, List[int]] = {}
        for i, (n, p, d) in enumerate(timers):
            if d:
                by.setdefault(p, []).append(i)
        return [v for v in by.values() if len(v) > 1]
    return []


def tick_locked(stall_starts: Sequence[float], ticks: Sequence[float],
                before_s: float = 0.010, after_s: float = 0.010) -> int:
    """Stall starts within [-before, +after] of a tick start."""
    t = sorted(ticks)
    n = 0
    for s in stall_starts:
        i = bisect.bisect_right(t, s + before_s) - 1
        if i >= 0 and -before_s <= s - t[i] <= after_s:
            n += 1
    return n


def summarize(d: dict) -> dict:
    st = d['stalls']
    ticks = [s for n, s, c in d['log'] if n.startswith(TICK_REF)]
    row = dict(file=d.get('file', ''), arm=d['arm'], switch_ms=d['switch_ms'], load=d['load'],
               max=round(d['stall_max_ms'], 1), rebuilds_per_s=round(len(d['waits']) / d['secs']),
               wait_cpu_s=round(sum(c for _, c in d['waits']) / 1e3, 2))
    for thr in (20, 30):
        starts = [s for s, g in st if g >= thr]
        row['ge%d' % thr] = len(starts)
        row['ge%d_tick' % thr] = tick_locked(starts, ticks)
    return row


def live_session_active() -> bool:
    lib = os.path.join(ROOT, 'tools', 'lib', 'live_session.sh')
    rc = subprocess.call(['bash', '-c', 'source "$0" && live_session', lib])
    return rc == 0


# ── rclpy side (imported lazily) ────────────────────────────────

def _ros_setup():
    assert os.environ.get('ROS_DOMAIN_ID') == '142' and os.environ.get('ROS_LOCALHOST_ONLY') == '1', \
        'run with ROS_DOMAIN_ID=142 ROS_LOCALHOST_ONLY=1'
    for p in (os.path.join(ROOT, 'ros_ws', 'src', 'jugglebot'), ROOT):
        if p not in sys.path:
            sys.path.insert(0, p)


def build():
    from teensy_link import TeensyLinkClient
    from tests.teensy_link.conftest import FakeTeensy
    import jugglebot.teensy_bridge_node as tbn
    assert tbn.__file__.startswith(ROOT), tbn.__file__   # this checkout, not an install
    teensy = FakeTeensy(bind_host='127.0.0.1', stream_port=0, rpc_port=0)
    teensy.start()
    client = TeensyLinkClient(teensy_addr=('127.0.0.1', teensy.stream_port),
                              rpc_port=teensy.rpc_port, local_bind_stream=0,
                              local_bind_rpc=0, bind_host='127.0.0.1')
    node = tbn.TeensyBridgeNode(client=client, boot_state_read=False, stow_on_shutdown=False)
    return teensy, client, node


def teardown(teensy, client, node):
    node.on_shutdown()
    client.stop()
    teensy.stop()


def feed(node, k):
    """One RX step: a heartbeat with realistic fields, one diagnostic per axis, a telemetry frame."""
    from teensy_link import protocol as p
    hb = p.HeartbeatT2J(t_teensy_us=k, link_state=int(p.LinkState.UP),
                        bus1_health=int(p.BusHealth.OK), bus2_health=int(p.BusHealth.OK),
                        fault_state=0, flags=0, uptime_ms=3_600_000 + 100 * k,
                        lead_clamp_mask=0, max_dev_leg=0xFF)
    node._on_heartbeat_t2j(0, k, hb.pack(), None)
    for a in range(9):
        try:
            node._on_diagnostic(0, k, p.Diagnostic(axis_id=a).pack(), None)
        except Exception:  # noqa: BLE001
            pass
    try:
        node._on_telemetry(0, k, p.Telemetry().pack(), None)
    except Exception:  # noqa: BLE001
        pass


_LS_BLOCKS = ('_link_age_us', '_latency_monitor_step', '_update_gap_snapshot', '_log_odrive_errors',
              '_track_hb_stale_episodes', '_note_sched_sample', '_note_downlink_sample',
              '_warn_on_sched_stop', '_log_stop_records', '_published_fault_state',
              '_platform_fw_version_str', '_odrive_fw_versions_str', '_bb_odrive_fw_versions_str',
              '_bb_fw_version_str', '_bb_status_kvs', '_hand_ball_sensor_str', '_can3_errors_str',
              '_bridge_tx_diag_str', '_leg_clamp_diag_str', '_bridge_fw_version_str',
              '_fwd_link_status_values')


def run_direct(a) -> dict:
    teensy, client, node = build()
    out: dict = {}
    try:
        for k in range(20):
            feed(node, k)
        for t in list(node.timers):
            cb = t.callback
            cpu = []
            for k in range(a.n):
                if k % 5 == 0:
                    feed(node, 100 + k)
                c0 = time.thread_time()
                cb()
                cpu.append((time.thread_time() - c0) * 1e3)
            out['%s@%.4gHz' % (cb.__name__, 1e9 / t.timer_period_ns)] = stats_ms(cpu)
        cur: Dict[str, float] = {}
        for b in _LS_BLOCKS:
            f = getattr(node, b, None)
            if f is None:
                continue

            def wrap(f=f, b=b):
                def w(*aa, **kw):
                    c0 = time.thread_time()
                    try:
                        return f(*aa, **kw)
                    finally:
                        cur[b] = cur.get(b, 0.0) + (time.thread_time() - c0) * 1e3
                return w
            setattr(node, b, wrap())
        pub = node.link_status_pub.publish

        def wpub(m):
            c0 = time.thread_time()
            try:
                return pub(m)
            finally:
                cur['publish'] = cur.get('publish', 0.0) + (time.thread_time() - c0) * 1e3
        node.link_status_pub.publish = wpub
        acc: Dict[str, List[float]] = {}
        for k in range(a.n):
            feed(node, 1000 + k)
            cur.clear()
            c0 = time.thread_time()
            node._publish_link_status()
            tot = (time.thread_time() - c0) * 1e3
            cur['rest'] = tot - sum(cur.values())
            cur['TOTAL'] = tot
            for b, v in cur.items():
                acc.setdefault(b, []).append(v)
        out['link_status_blocks'] = {b: stats_ms(v) for b, v in acc.items()}
    finally:
        teardown(teensy, client, node)
    return out


def run_spin(a) -> dict:
    import gc
    from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
    if a.load and live_session_active():
        raise SystemExit('refused: a robot session is live (tools/lib/live_session.sh)')
    if a.switch_ms:
        sys.setswitchinterval(a.switch_ms / 1e3)
    teensy, client, node = build()
    log: List[Tuple[str, float, float]] = []     # (name, wall start, cpu ms)
    meta = []
    timers = list(node.timers)
    for t in timers:
        cb = t.callback
        name = '%s@%.4gHz' % (cb.__name__, 1e9 / t.timer_period_ns)
        meta.append((cb.__name__, t.timer_period_ns, t.callback_group is node.default_callback_group))
        if a.arm == 'nullall' or (a.arm == 'null' and cb.__name__ == '_publish_link_status'):
            cb = (lambda: None)

        def w(cb=cb, name=name):
            s = time.time()
            c0 = time.thread_time()
            try:
                return cb()
            finally:
                log.append((name, s, (time.thread_time() - c0) * 1e3))
        t.callback = w
    for group in merge_plan(meta, a.arm):
        cbs = [timers[i].callback for i in group]
        period_s = timers[group[0]].timer_period_ns / 1e9
        for i in group:
            node.destroy_timer(timers[i])

        def dispatch(cbs=cbs):
            for c in cbs:
                try:
                    c()
                except Exception:  # noqa: BLE001 -- prototype: one callback must not skip the rest
                    pass
        node.create_timer(period_s, dispatch)
    if a.gc_freeze:
        gc.collect()
        gc.freeze()
    gcs: List[Tuple[float, int, float]] = []
    gst: Dict[str, float] = {}

    def gccb(phase, info):
        if phase == 'start':
            gst['t'] = time.perf_counter()
        else:
            gcs.append((time.time(), info['generation'], (time.perf_counter() - gst['t']) * 1e3))
    gc.callbacks.append(gccb)
    stop = threading.Event()
    stalls: List[Tuple[float, float]] = []

    def setpoint_shaped():
        prev = None
        ev = threading.Event()
        while not stop.is_set():
            t = time.monotonic()
            if prev is not None and (t - prev) * 1e3 >= STALL_LOG_MS:
                stalls.append((time.time() - (t - prev), (t - prev) * 1e3))
            prev = t
            ev.wait(0.001)

    def rx():
        k = 0
        while not stop.is_set():
            feed(node, k)
            k += 1
            time.sleep(0.1)

    ex = SingleThreadedExecutor() if a.arm == 'single' else MultiThreadedExecutor()
    ex.add_node(node)
    waits: List[Tuple[float, float]] = []
    orig = ex.wait_for_ready_callbacks

    def wwait(*aa, **kw):
        s0 = time.time()
        c0 = time.thread_time()
        try:
            return orig(*aa, **kw)
        finally:
            waits.append((s0, (time.thread_time() - c0) * 1e3))
    ex.wait_for_ready_callbacks = wwait
    burners = [subprocess.Popen([sys.executable, '-c', 'while 1: pass']) for _ in range(a.load)]
    ths = [threading.Thread(target=setpoint_shaped, daemon=True), threading.Thread(target=rx, daemon=True)]
    for t in ths:
        t.start()
    t_begin = time.time()
    c_begin = time.process_time()
    t_end = time.monotonic() + a.secs
    try:
        while time.monotonic() < t_end:
            ex.spin_once(timeout_sec=0.1)
    finally:
        stop.set()
        for b in burners:
            b.kill()
        time.sleep(0.05)
        proc_cpu = time.process_time() - c_begin
        ex.shutdown()
        teardown(teensy, client, node)
    warm = t_begin + 2.0
    st = [s for s in stalls if s[0] > warm]
    per: Dict[str, List[float]] = {}
    for n, s, c in log:
        per.setdefault(n, []).append(c)
    return dict(arm=a.arm, switch_ms=sys.getswitchinterval() * 1e3, load=a.load, secs=a.secs,
                gc_freeze=a.gc_freeze, proc_cpu_s=round(proc_cpu, 2),
                stall_max_ms=max([g for _, g in st] or [0.0]),
                callbacks={n: stats_ms(v) for n, v in sorted(per.items())},
                gcs=[g for g in gcs if g[1] == 2 or g[2] > 5][:50],
                stalls=st, log=[x for x in log if x[1] > warm],
                waits=[w for w in waits if w[0] > warm], secs_after_warmup=a.secs - 2.0)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('mode', choices=['direct', 'spin', 'summary'])
    ap.add_argument('--arm', choices=ARMS, default='base')
    ap.add_argument('--n', type=int, default=300)
    ap.add_argument('--secs', type=float, default=30.0)
    ap.add_argument('--switch-ms', type=float, default=0.0)
    ap.add_argument('--load', type=int, default=0)
    ap.add_argument('--gc-freeze', action='store_true')
    ap.add_argument('--glob', default=os.path.join(OUT_DIR, 'spin_*.json'))
    ap.add_argument('--out', default=None)
    a = ap.parse_args(argv)
    if a.mode == 'summary':
        for f in sorted(glob.glob(a.glob)):
            d = json.load(open(f))
            d['secs'] = d.get('secs_after_warmup', d['secs'])
            d['file'] = os.path.basename(f)
            print(json.dumps(summarize(d)))
        return 0
    _ros_setup()
    import rclpy
    # mergeswitch: the node's own parameter, exactly as the launch passes it
    rclpy.init(args=(['--ros-args', '-p', 'bridge_merge_timers:=true']
                     if a.arm == 'mergeswitch' else None))
    try:
        res = run_direct(a) if a.mode == 'direct' else run_spin(a)
    finally:
        rclpy.shutdown()
    os.makedirs(OUT_DIR, exist_ok=True)
    tag = a.arm + ('_sw%g' % a.switch_ms if a.switch_ms else '')
    out = a.out or os.path.join(OUT_DIR, '%s_%s_%s.json' % (a.mode, tag, time.strftime('%Y%m%d-%H%M%S')))
    json.dump(res, open(out, 'w'))
    if a.mode == 'spin':
        res['secs'] = res['secs_after_warmup']
        print(json.dumps(summarize(res)))
    else:
        print(json.dumps(res, indent=1))
    print('wrote', out)
    return 0


if __name__ == '__main__':
    sys.exit(main())
