"""tools/probes/bridge_tick_profile.py: the pure helpers, without rclpy (BUG-58 / FEAT-72).

The probe's spin and direct modes need Foxy rclpy and are run by hand; these tests pin the
parts that decide what an arm merges and how a run is scored, and that importing the probe
does not import rclpy.
"""
from __future__ import annotations

import importlib.util
import pathlib
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
PROBE = ROOT / 'tools' / 'probes' / 'bridge_tick_profile.py'
_spec = importlib.util.spec_from_file_location('bridge_tick_profile', PROBE)
btp = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(btp)

MS = 1_000_000
# (callback name, period ns, in the default group) in a creation order like the bridge's
TIMERS = [
    ('_publish_robot_state', 10 * MS, True),
    ('_publish_hand_telemetry', 10 * MS, True),
    ('_publish_link_status', 100 * MS, True),
    ('_drain_cone_catch_events', 10 * MS, True),
    ('_publish_cone_heartbeat', 100 * MS, True),
    ('_drain_wave_record_events', 10 * MS, True),
    ('_publish_bb_axis_estimates', 10 * MS, True),
    ('_publish_leg_cmd_executed', 10 * MS, True),
    ('_publish_udp_diag', 1000 * MS, True),
    ('_version_check_poll', 1000 * MS, False),   # its own callback group: never merged
    ('_wave_intent_tick', 200 * MS, False),
]


def test_import_does_not_pull_rclpy():
    code = ('import importlib.util, sys; s = importlib.util.spec_from_file_location("p", %r); '
            'm = importlib.util.module_from_spec(s); s.loader.exec_module(m); '
            'print("rclpy" in sys.modules)' % str(PROBE))
    out = subprocess.run([sys.executable, '-I', '-c', code], capture_output=True, text=True, check=True)
    assert out.stdout.strip() == 'False'


def test_merge100_merges_the_four_drains_in_creation_order():
    assert btp.merge_plan(TIMERS, 'merge100') == [[3, 5, 6, 7]]


def test_mergerate_merges_default_group_per_period_and_leaves_other_groups():
    plan = btp.merge_plan(TIMERS, 'mergerate')
    assert plan == [[0, 1, 3, 5, 6, 7], [2, 4]]       # the lone 1 Hz default timer needs no merge
    assert all(9 not in g and 10 not in g for g in plan)


def test_other_arms_merge_nothing():
    for arm in ('base', 'null', 'nullall', 'single', 'mergeswitch'):
        assert btp.merge_plan(TIMERS, arm) == []


def test_tick_locked_window_is_inclusive_both_sides():
    ticks = [10.0, 10.1, 10.2]
    starts = [9.991, 10.009, 10.05, 10.111, 10.189, 10.192]
    # in: 9.991 (9 ms before 10.0), 10.009, 10.192 (8 ms before 10.2);
    # out: 10.05, 10.111 (11 ms after 10.1), 10.189 (11 ms before 10.2)
    assert btp.tick_locked(starts, ticks) == 3


def test_stats_and_summary():
    assert btp.stats_ms([]) is None
    s = btp.stats_ms([1.0, 2.0, 3.0])
    assert s['med'] == 2.0 and s['max'] == 3.0 and s['n'] == 3
    d = dict(arm='base', switch_ms=5.0, load=36, secs=10.0, stall_max_ms=31.25,
             stalls=[(10.095, 25.0), (10.15, 35.0), (10.5, 5.0)],
             log=[('_publish_bb_heartbeat@10Hz', 10.0 + 0.1 * k, 0.1) for k in range(10)],
             waits=[(10.0, 0.5)] * 50)
    row = btp.summarize(d)
    assert (row['ge20'], row['ge20_tick'], row['ge30'], row['ge30_tick']) == (2, 1, 1, 0)
    assert row['rebuilds_per_s'] == 5 and row['max'] == 31.2
