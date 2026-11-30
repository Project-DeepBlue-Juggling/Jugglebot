"""``sim/human_catch_gate.py`` -- the ``human_catch`` Pattern's sim gate
(IDEA-16): the 27 recorded lobs of the Sitting of 2026-11-30 replayed through
the executor's own install gate.

**Marker policy: UNMARKED (per-commit).**  It drives ``motion/skills``
(the schedule, the policy's edge aim, ``executor.check_segment``), the
hardware-safety surface that is never demoted to ``nightly``.

The oracle check (report-human-catch.md step 2: the harness must reproduce
the Sitting's refusals "within a lob or two" before it can gate steps 3-5),
at the limits that Sitting flew (600 / 8000 / 200000, Hand 4500), probed
2026-12-01:

* live ``SETTLE_SITE``: 459 465 476 480 484 487 493 499 505 512 529 (11).
  The harness refuses the same set less 480 (10): its plan-time Fit is
  31-33 mm outside the box, so the edge aim takes it here; live the gate
  refused it (the live revision at the plan instant is not in the fixture).
* live installs: 16 lobs with bag data; the harness plans 15 of them OK and
  refuses 541 ``LIMIT_JERK`` (264k at plan lead 0.544 s, the shortest of
  the day; live it installed, its live peak is not logged).
"""
from __future__ import annotations

import math

import numpy as np
import pytest

from sim import human_catch_gate as g

LIVE_SETTLE_SITE = {459, 465, 476, 480, 484, 487, 493, 499, 505, 512, 529}
#: The two documented differences between the harness and the live gate.
KNOWN_DIFF = {480, 541}


@pytest.fixture(scope='module')
def lobs():
    return g.load_lobs()


@pytest.fixture(scope='module')
def level(lobs):
    gate = g.HumanCatchGate(limits=(600.0, 8000.0, 200000.0, 4500.0))
    return {r.id: r for r in gate.run(lobs)}


def test_fixture_is_the_27_lobs_with_bag_data(lobs):
    assert len(lobs) == 27
    assert sum(1 for lob in lobs if lob.outcome.startswith('REFUSED')) == 11


def test_level_reproduces_the_live_settle_site_refusals(level):
    refused = {i for i, r in level.items() if r.code == 'SETTLE_SITE'}
    assert refused == LIVE_SETTLE_SITE - KNOWN_DIFF


def test_level_plans_every_live_install_but_the_known_one(level, lobs):
    installed = {lob.id for lob in lobs if not lob.outcome.startswith('REFUSED')}
    ok = {i for i, r in level.items() if r.ok}
    assert installed - KNOWN_DIFF <= ok
    assert ok - installed <= KNOWN_DIFF
    for i in ok:
        vel, acc, jerk = level[i].peaks
        assert vel <= 600.0 and acc <= 8000.0 and jerk <= 200000.0


def test_zero_pretilt_is_the_level_gate_exactly():
    gate = g.HumanCatchGate(pretilt_deg=0.0, pretilt_az_deg=36.0)
    assert gate.tilt == (0.0, 0.0)
    assert not gate.held


def test_pretilt_is_clamped_at_the_receive_tilt_cap():
    rx, ry = g.pretilt(20.0, 36.0)
    assert math.degrees(math.hypot(rx, ry)) == pytest.approx(12.0, abs=1e-6)
    # leans toward the thrower's azimuth: the Cup axis xy points at +36 deg
    axis = g.tg.cup_axis(rx, ry)
    assert math.degrees(math.atan2(axis[1], axis[0])) == pytest.approx(36.0,
                                                                       abs=1e-6)


def test_held_axis_catch_cannot_take_a_lob(lobs):
    """The reload's held-axis branch is not the human_catch pre-tilt: its
    capture move slides at most 46 mm onto the held line (2026-12-01 probe:
    lob 490, 24 mm from the wait Site, needs 52.6 mm at 8 deg)."""
    gate = g.HumanCatchGate(pretilt_deg=8.0, catch_mode='held')
    lob = next(lob for lob in lobs if lob.id == 490)
    assert gate.check(lob).code == 'CATCH_AXIS'


def test_residual_of_a_level_cup_is_the_arrival_angle(lobs):
    lob = lobs[0]
    v = lob.vel_mm_s
    angle = math.degrees(math.atan2(np.hypot(v[0], v[1]), -v[2]))
    assert g.residual_deg((0.0, 0.0), v) == pytest.approx(angle, abs=1e-6)
