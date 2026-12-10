"""BUG-176 / I-LEVEL-3: a held Catch is planned in the frame its seed was
commanded in, whatever the dispatch timing.

The live refusal (Sitting 2026-12-02, launch 3): a ``human_catch`` Catch at a
held Tilt, dispatched from WAITING seconds after the pre-tilt (or return)
REST ended, was refused ``TILT_PIN``: "seed attitude off the held receive
attitude (-2.3511 deg, 3.2361 deg) = 0.0769 deg > 0.0573 deg".  The node
seeds such a Catch live (``_cycle_start_state``) and keys its levelling frame
on the seed's x/y through the tilt map, while the REST that commanded that
attitude was planned in the frame keyed at ITS seed; the map's change across
the REST's travel is the gap.

CONFIRMED RECIPE (probe ``scratchpad/probe/probe_repro.py``, 2026-12-03,
against the shipped map ``tilt_calibration.yaml`` 2026-08-10-3bf7964f and the
Sitting's effective offset x=-0.003070 y=+0.011941 rad): the pre-tilt REST at
4 deg from a seed at platform (0, 0) (the Active pose after the Leg 0
recovery) to the wait Site ends at platform (-47.1, +2.3) mm; the map residual
is (-0.000491, -0.001077) rad at the start and (+0.000072, +0.000148) rad at
the end, so the re-keyed seed reads 0.0774 deg off the hold (live 0.0769 and
0.0770) and the Catch is refused, while the same Catch seeded from the record
(no ``seed_rest``) plans.  This test pins those two residuals as constants
(the map file is not tracked) and composes them as ``correction_for_pose``
does (``correction_from_offset(offset + residual)``).  Deterministic: no
randomness, a fixed lob (490, the nearest to the wait Site).

IDENTITY, NOT SIZE (2026-12-06).  The first fix inherited the record's frame
only when the two frames differed by less than 2e-3 rad per element.  At the
Sitting of 2026-12-06 (robot-2) the REST back to the wait Site started at far
Catch Sites and the map's change across it was 2.2e-3 to 4.2e-3 rad, so the
bound read map travel as a re-level and TILT_PIN refused 29 of 53 tilted human
Throws at 0.126-0.239 deg.  PROBE (``scratchpad/probe2/probe_gap.py``,
2026-12-06, the shipped map, ``check_segment``): a REST from platform
(150, -70) to the wait Site gives a 0.2468 deg gap (4 deg; 0.2437 at 8 deg),
max element difference 3.41e-3 rad, refused ``TILT_PIN`` by the 2e-3 bound
and planned with it lifted (margin 0.672 and 0.694).  I-LEVEL-3 now compares
the frames' ``levelling_source`` (effective offset, tilt map version) by
equality.  ``RES_FAR`` is the map residual at (150, -70).
"""
from __future__ import annotations

import dataclasses

import numpy as np
import pytest

from sim import human_catch_gate as g
from jugglebot.motion import levelling
from jugglebot.motion import unified_cycle as uc
from jugglebot.motion.skills import executor as ex
from jugglebot.motion.skills import nominate as nom
from jugglebot.motion.skills import schedule as sc
from jugglebot.motion.skills import segments as sg

LIMITS = (600.0, 5200.0, 200000.0, 4500.0)
#: The Sitting's effective gravity offset (launch log line 289).
OFFSET = (-0.0030701, 0.0119407)
#: Tilt map residual at the REST's seed (0, 0) and at its terminal.
RES_START = (-0.000491, -0.001077)
RES_END = (0.000072, 0.000148)
#: Tilt map residual at a far Catch Site, platform (150, -70) (probe above).
RES_FAR = (-0.003341, -0.002485)
#: The frame source the node builds beside the matrix (I-LEVEL-3): the
#: effective offset and the map version.  One source for every frame here
#: unless a test re-levels.
SOURCE = (OFFSET[0], OFFSET[1], '2026-08-10-3bf7964f')


def _frame(res):
    return levelling.correction_from_offset(OFFSET[0] + res[0],
                                            OFFSET[1] + res[1])


def _setup(deg, start_xy=(0.0, 0.0), res_start=RES_START):
    gate = g.HumanCatchGate(limits=LIMITS, pretilt_deg=deg,
                            catch_mode='fixed', with_return=False)
    lvl = nom.rest_state(gate.wait_rest_mm())
    pose = np.array(lvl.pose, dtype=float)
    pose[:2] = start_xy
    seed0 = uc.CycleState.at_rest(pose, lvl.hand_rev,
                                  levelling_correction=_frame(res_start),
                                  levelling_source=SOURCE)
    rest = sg.plan_segment(
        sc.REST, seed0,
        sg.RestTerminal(rest_site_mm=gate.wait_rest_mm(), t_rest_s=1.75,
                        tilt=gate.tilt, holds_ball=False),
        gate.cfg, gate.limits, gate.geom)
    record = ex.PlanRecord(plan=rest.plan, meta=rest.meta, t0_s=0.0)
    t_now = record.end_s + 3.0          # WAITING: the REST ended long ago
    lob = next(lob for lob in g.load_lobs() if lob.id == 490)
    sched = sc.compile_human_catch(
        np.array([lob.fit_xy[0], lob.fit_xy[1], g.st.CATCH_CUP_Z_MM]),
        lob.vel_mm_s, t_now + lob.plan_lead_s, t_now,
        g.DISPATCH_LOOKAHEAD_S, fixed_tilt=gate.tilt)
    sk = sched.skills[0]
    lp = sk.landing_prior
    term = ex.CatchTerminal(
        landing_mm=lp.pos_mm, landing_vel_mm_s=lp.vel_mm_s,
        t_land_s=float(lp.t_land_abs_s), rest_site_mm=sk.site.rest_site_mm(),
        then_throw=None, hold_tilt=None, receive_tilt=None,
        fixed_tilt=sk.fixed_tilt)
    end = np.asarray(rest.plan.pose[-1], dtype=float)
    # The node's live seed: the terminal hold, frame re-keyed at its x/y.
    live = uc.CycleState.at_rest(end, float(rest.plan.hand_rev[-1]),
                                 levelling_correction=_frame(RES_END),
                                 levelling_source=SOURCE)
    return gate, record, live, term, sk


def _check(gate, record, seed_rest, term, sk):
    return ex.check_segment(record, seed_rest, sc.CATCH, term, sk.dispatch_s(),
                            cfg=gate.cfg, limits=gate.limits, geom=gate.geom,
                            reserve_fresh_lead=True)


@pytest.mark.parametrize('deg', [4.0, 8.0])
def test_a_late_held_catch_plans_in_its_seeds_frame(deg):
    """The live, late-dispatched route plans exactly as the on-time one."""
    gate, record, live, term, sk = _setup(deg)
    # The re-keyed seed is off the hold by more than the seam tolerance:
    # this is the live refusal's premise, measured, not assumed.
    pin, _ = uc._seed_tilt_pins(live, live.levelling_correction)
    gap = float(np.hypot(*(pin - np.asarray(gate.tilt))))
    assert gap > uc.HOLD_TILT_SEAM_TOL_RAD
    late = _check(gate, record, live, term, sk)
    on_time = _check(gate, record, None, term, sk)
    assert on_time.planned, on_time.message
    assert late.planned, late.message          # TILT_PIN before the fix
    assert late.margin == pytest.approx(on_time.margin, abs=1e-12)


def test_the_held_seed_takes_the_records_frame_only_on_its_terminal():
    """``_held_seed_frame``: a held Catch on the record's terminal takes the
    record's frame; a seed off the terminal, or a window that does not hold
    its attitude, keeps the live one."""
    _gate, record, live, term, _sk = _setup(4.0)
    rec_c = record.meta.levelling_correction
    on = ex._held_seed_frame(live, record, sc.CATCH, term)
    assert np.array_equal(on.levelling_correction, rec_c)
    moved = dataclasses.replace(live, pose=np.asarray(live.pose) + np.r_[
        1e-3, 0, 0, 0, 0, 0])
    assert ex._held_seed_frame(moved, record, sc.CATCH, term) is moved
    free = dataclasses.replace(term, fixed_tilt=None)
    assert ex._held_seed_frame(live, record, sc.CATCH, free) is live
    assert ex._held_seed_frame(live, None, sc.CATCH, term) is live
    # A reload CATCH (hold_tilt) keeps the live lookup until it has been flown.
    reload_like = dataclasses.replace(term, fixed_tilt=None, hold_tilt=0.05)
    assert ex._held_seed_frame(live, record, sc.CATCH, reload_like) is live
    # Map travel of any size, one source: the record's frame is inherited.
    far = dataclasses.replace(live, levelling_correction=np.asarray(
        live.levelling_correction, dtype=float) + 5e-3)
    assert np.array_equal(
        ex._held_seed_frame(far, record, sc.CATCH, term).levelling_correction,
        rec_c)
    # A re-level, a trim or a map reload since the record (a new source),
    # however small the frame change, is the next install's frame
    # (C-LEVEL-1): the live frame is kept.
    for src in ((OFFSET[0] + 1e-4, OFFSET[1], SOURCE[2]),
                (OFFSET[0], OFFSET[1], 'another-map'), None):
        relevel = dataclasses.replace(live, levelling_source=src)
        assert ex._held_seed_frame(relevel, record, sc.CATCH, term) is relevel


@pytest.mark.parametrize('deg', [4.0, 8.0])
def test_map_travel_far_from_the_wait_site_still_plans(deg):
    """The 2026-12-06 refusal: the REST back to the wait Site started at a far
    Catch Site, so the map's change across it (0.24 deg, 3.4e-3 rad per
    element) exceeded the old 2e-3 rad bound.  One source: it plans."""
    gate, record, live, term, sk = _setup(deg, (150.0, -70.0), RES_FAR)
    pin, _ = uc._seed_tilt_pins(live, live.levelling_correction)
    gap = float(np.hypot(*(pin - np.asarray(gate.tilt))))
    assert gap > np.radians(0.2)                  # 0.2468 / 0.2437 deg
    diff = np.max(np.abs(np.asarray(live.levelling_correction)
                         - np.asarray(record.meta.levelling_correction)))
    assert diff > 2e-3                            # past the retired bound
    late = _check(gate, record, live, term, sk)
    on_time = _check(gate, record, None, term, sk)
    assert on_time.planned, on_time.message
    assert late.planned, late.message
    assert late.margin == pytest.approx(on_time.margin, abs=1e-12)


def test_a_relevel_since_the_record_keeps_the_live_frame():
    """The safety half: after a re-level the record's frame is stale and must
    NOT be inherited.  The seed's source differs (a new offset), so the Catch
    is planned in its live frame and the pin refuses, nothing moved, exactly
    as before BUG-176's fix; the next REST re-seats the Platform."""
    gate, record, live, term, sk = _setup(4.0)
    # `level` measured the offset 1e-3 rad further in x than when the record
    # was planned; the node keys the live frame on the new offset.
    new_offset = (OFFSET[0] + 1e-3, OFFSET[1])
    relevel = dataclasses.replace(
        live, levelling_correction=levelling.correction_from_offset(
            new_offset[0] + RES_END[0], new_offset[1] + RES_END[1]),
        levelling_source=(new_offset[0], new_offset[1], SOURCE[2]))
    got = ex._held_seed_frame(relevel, record, sc.CATCH, term)
    assert got is relevel
    res = _check(gate, record, relevel, term, sk)
    assert not res.planned
    assert 'TILT_PIN' in res.message, res.message


# -- I-LEVEL-4: a human_catch REST is levelled at the Site it ends at ---------
#
# Owner decision 2026-12-06 ("fix the return move").  PROBE
# (``scratchpad/probe2b/probe_site.py``, 2026-12-06): the return REST from
# platform (150, -70) to the wait Site, flagged, ends at (-47.218, +2.383) mm at
# 4 deg and (-43.692, +4.944) at 8 deg; ``rest_site_key_xy`` predicts both to
# 2e-13 mm.  Its end attitude is 5.8e-5 deg (4 deg) and 1.2e-4 deg (8 deg) off
# the map-true hold at that x/y, against 0.2469 / 0.2467 deg unflagged; knot 0
# is the seed bit for bit and the knot 0 -> 1 tilt step is 1.3e-6 / 2.9e-6 rad.
# ``RES_END`` is the map residual there (the probe's (-47.1, +2.3) to 0.2 mm,
# 3e-6 rad of map change at the map's 1.3e-5 rad/mm gradient: a constant is
# enough for the frame the node would build).


def _site_rest(deg, flagged=True):
    gate = g.HumanCatchGate(limits=LIMITS, pretilt_deg=deg,
                            catch_mode='fixed', with_return=False)
    lvl = nom.rest_state(gate.wait_rest_mm())
    pose = np.array(lvl.pose, dtype=float)
    pose[:2] = (150.0, -70.0)          # the previous Catch ended far away
    seed0 = uc.CycleState.at_rest(pose, lvl.hand_rev,
                                  levelling_correction=_frame(RES_FAR),
                                  levelling_source=SOURCE)
    term = sg.RestTerminal(rest_site_mm=gate.wait_rest_mm(), t_rest_s=1.75,
                           tilt=gate.tilt, holds_ball=False,
                           frame_at_site=flagged,
                           site_frame=(_frame(RES_END), SOURCE))
    record, res, _seg = ex.install_segment(None, seed0, sc.REST, term, 0.0,
                                           cfg=gate.cfg, limits=gate.limits,
                                           geom=gate.geom)
    assert res.accepted, res.message
    return gate, seed0, term, record


def _held_catch(gate, record, deg):
    t_now = record.end_s + 3.0
    lob = next(lob for lob in g.load_lobs() if lob.id == 490)
    sched = sc.compile_human_catch(
        np.array([lob.fit_xy[0], lob.fit_xy[1], g.st.CATCH_CUP_Z_MM]),
        lob.vel_mm_s, t_now + lob.plan_lead_s, t_now,
        g.DISPATCH_LOOKAHEAD_S, fixed_tilt=gate.tilt)
    sk = sched.skills[0]
    lp = sk.landing_prior
    term = ex.CatchTerminal(
        landing_mm=lp.pos_mm, landing_vel_mm_s=lp.vel_mm_s,
        t_land_s=float(lp.t_land_abs_s), rest_site_mm=sk.site.rest_site_mm(),
        then_throw=None, hold_tilt=None, receive_tilt=None,
        fixed_tilt=sk.fixed_tilt)
    return term, sk


@pytest.mark.parametrize('deg', [4.0, 8.0])
def test_a_return_rest_levels_at_the_wait_site(deg):
    """The return REST from a far Catch ends map-true at the wait Site, with
    no step at its seam, and the next held Catch plans with ~0 gap whether it
    inherits the REST's frame or the node looks the frame up afresh."""
    gate, seed0, term, record = _site_rest(deg)
    plan = np.asarray(record.plan.pose, dtype=float)
    # The REST is planned in the Site's frame, under the same source.
    assert np.array_equal(record.meta.levelling_correction, _frame(RES_END))
    assert record.meta.levelling_source == SOURCE
    # The key the node looks the frame up at IS where the Platform ends.
    key = ex.rest_site_key_xy(term, _frame(RES_END))
    assert np.allclose(key, plan[-1][:2], rtol=0.0, atol=1e-6)
    # No step at the seam: knot 0 is the seed bit for bit, and the first
    # knot moves the attitude by micro-radians (the smoothstep's start).
    assert np.array_equal(plan[0], np.asarray(seed0.pose, dtype=float))
    assert np.max(np.abs(plan[1][3:5] - plan[0][3:5])) < 1e-5
    # Map-true at the wait Site: the end attitude read through the Site's
    # frame is the hold, to the rz projection's 1e-4 deg.
    end_g = uc._tilt_to_gravity(plan[-1][3:5], _frame(RES_END))
    assert np.degrees(np.hypot(*(end_g - np.asarray(gate.tilt)))) < 1e-3
    # Unflagged (the seed's frame) it was a quarter degree off.
    _g, _s, _t, old = _site_rest(deg, flagged=False)
    old_g = uc._tilt_to_gravity(np.asarray(old.plan.pose)[-1][3:5],
                                _frame(RES_END))
    assert np.degrees(np.hypot(*(old_g - np.asarray(gate.tilt)))) > 0.2
    # The next held Catch: the node's fresh lookup at the wait Site and the
    # inherited frame are one frame, and the seam gap is ~0.
    cterm, sk = _held_catch(gate, record, deg)
    live = uc.CycleState.at_rest(plan[-1], float(record.plan.hand_rev[-1]),
                                 levelling_correction=_frame(RES_END),
                                 levelling_source=SOURCE)
    pin, _ = uc._seed_tilt_pins(live, live.levelling_correction)
    assert np.degrees(np.hypot(*(pin - np.asarray(gate.tilt)))) < 1e-3
    late = _check(gate, record, live, cterm, sk)
    on_time = _check(gate, record, None, cterm, sk)
    assert on_time.planned, on_time.message
    assert late.planned, late.message
    assert late.margin == pytest.approx(on_time.margin, abs=1e-12)


def test_a_rest_without_the_flag_is_unchanged():
    """Every other REST (Columns, Feeds, the closing level REST): the flag
    defaults False on the Skill, the terminal and the wire, and an unflagged
    REST's seed is passed through untouched, so its plan is bit for bit the
    plan before I-LEVEL-4.  A flagged REST is re-framed only on a fresh,
    not-post-release seed, and only when the node built the frame."""
    site = sc.Site('W', np.array([-50.0, 0.0, 830.0]))
    [rest] = sc.compile_reload_wait(site, 1.0, 0.0, holds_ball=False).skills
    assert rest.rest_frame_at_site is False
    assert sg.RestTerminal(rest_site_mm=[0, 0, 685.5],
                           t_rest_s=1.0).frame_at_site is False
    gate, seed0, term, _rec = _site_rest(4.0, flagged=False)
    assert ex._site_frame_seed(seed0, sc.REST, term) is seed0
    flagged = dataclasses.replace(term, frame_at_site=True)
    assert ex._site_frame_seed(seed0, sc.CATCH, flagged) is seed0
    assert ex._site_frame_seed(
        seed0, sc.REST, dataclasses.replace(flagged, site_frame=None)) is seed0
    post = dataclasses.replace(seed0, post_release=True)
    assert ex._site_frame_seed(post, sc.REST, flagged) is post
    got = ex._site_frame_seed(seed0, sc.REST, flagged)
    assert np.array_equal(got.levelling_correction, _frame(RES_END))
    # An unflagged REST plans exactly as with no site frame at all.
    bare = dataclasses.replace(term, site_frame=None)
    a, _r, _s = ex.install_segment(None, seed0, sc.REST, term, 0.0,
                                   cfg=gate.cfg, limits=gate.limits,
                                   geom=gate.geom)
    b, _r, _s = ex.install_segment(None, seed0, sc.REST, bare, 0.0,
                                   cfg=gate.cfg, limits=gate.limits,
                                   geom=gate.geom)
    assert np.array_equal(a.plan.pose, b.plan.pose)
    assert np.array_equal(a.meta.levelling_correction, _frame(RES_FAR))
