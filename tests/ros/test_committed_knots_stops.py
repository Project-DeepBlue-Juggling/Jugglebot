"""I-WIRE-8 (proposed) for the node's stops: holds and graceful stops.

The skill-stack installs are checked in
``tests/motion/test_committed_knots_contract.py``.  A hold, graceful stop,
pending-stop retry or follower input-loss stop is installed by
``TrajectoryNode._install_stop_at_wire_horizon`` (emit-lead P3): seeded with
the stream's state at ``h`` (the committed horizon, below) and installed with
``t0 = h``.  ``h_wire`` is the first UNSAMPLED stamp: the last frame already
published is stamped ``h_wire - dt``; its
committed Knots run to ``h_wire + (C - 2)*dt``.  FW 54 accepts a late successor
there without a continuity test, so a stop that changed them would, in a
stall, leave the firmware playing the old Knots and then stepping onto the
stop (design F2); hence ``h`` is the committed horizon, not ``h_wire``.

FIXED 2026-11-29 (owner decision): stops are seeded at the COMMITTED horizon
``t_next + (WIRE_READ_KNOTS - 2)*dt`` (``_wire_horizon``), so the stop changes
nothing at or before the last committed Knot of a published frame, at every C.
It begins ``C - 2`` knots later than the emit-lead wire horizon (one knot at
the configured C = 3).

Drives the REAL emitter tick by tick through the P3 harness and compares, for
every frame published before the stop, its committed Knots against every
later frame that carries the same instant.
"""
from __future__ import annotations

import numpy as np
import pytest

import jugglebot.hardware_config as hw
from jugglebot.motion.skills import schedule as sk_sched
from tests.ros.test_stop_at_wire_horizon import (
    _DEFERRED, _SITES, _drive, _phases, _scenario)

DT = float(hw.JB_TRAJ_KNOT_DT_S)
C = sk_sched.COMMITTED_KNOTS
POS_TOL_MM = 1e-6
VEL_TOL_MM_S = 1e-4

_LEG = [('ext_mm', 'vel_mm_s'), ('cmd_next_mm', 'vel_next_mm_s'),
        ('cmd_next2_mm', 'vel_next2_mm_s')]


def _leg_knot(frame, j):
    if j < 3:
        return (np.asarray(frame[_LEG[j][0]], float),
                np.asarray(frame[_LEG[j][1]], float))
    return (np.asarray(frame['cmd_deep_mm'], float)[j - 3],
            np.asarray(frame['vel_deep_mm_s'], float)[j - 3])


def committed_rewrites(frames, i_first, n_knots):
    """``[(a, j, dp, dv)]``: committed Knot ``j`` of published frame ``a``
    that a later frame carries differently (legs)."""
    out = []
    for a in range(i_first):
        t_a, f_a = frames[a]
        for j in range(C):
            s = t_a + j * DT
            for t_b, f_b in frames[i_first:]:
                jb = int(round((s - t_b) / DT))
                if not 0 <= jb < n_knots or abs(t_b + jb * DT - s) > 1e-9:
                    continue
                pa, va = _leg_knot(f_a, j)
                pb, vb = _leg_knot(f_b, jb)
                dp = float(np.max(np.abs(pa - pb)))
                dv = float(np.max(np.abs(va - vb)))
                if dp > POS_TOL_MM or dv > VEL_TOL_MM_S:
                    out.append((a - i_first, j, dp, dv))
    return out


@pytest.mark.parametrize('kind', ['rest', 'throw'])
@pytest.mark.parametrize('site', sorted(_SITES))
def test_a_stop_never_rewrites_a_committed_knot(kind, site):
    bad = []
    for phase in _phases(2):
        node, t0, T = _scenario(kind)
        frames, i_req = _drive(node, t0, T, _SITES[site], phase=phase,
                               deferred=site in _DEFERRED)
        i_first = i_req + (1 if site in _DEFERRED else 0)
        n = int(node._emitter.frame_knots)
        bad += [(phase,) + r for r in committed_rewrites(frames, i_first, n)]
    print('STOP-CONTRACT %s/%s C=%d %r' % (site, kind, C, bad))
    assert not bad, bad
