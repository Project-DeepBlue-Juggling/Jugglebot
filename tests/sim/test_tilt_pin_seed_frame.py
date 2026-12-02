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


def _frame(res):
    return levelling.correction_from_offset(OFFSET[0] + res[0],
                                            OFFSET[1] + res[1])


def _setup(deg):
    gate = g.HumanCatchGate(limits=LIMITS, pretilt_deg=deg,
                            catch_mode='fixed', with_return=False)
    lvl = nom.rest_state(gate.wait_rest_mm())
    pose = np.array(lvl.pose, dtype=float)
    pose[:2] = 0.0
    seed0 = uc.CycleState.at_rest(pose, lvl.hand_rev,
                                  levelling_correction=_frame(RES_START))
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
                                 levelling_correction=_frame(RES_END))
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
    # A re-level since the record (a frame further off than the map term)
    # is the next install's frame, C-LEVEL-1: the live frame is kept.
    far = dataclasses.replace(live, levelling_correction=np.asarray(
        live.levelling_correction, dtype=float) + 5e-3)
    assert ex._held_seed_frame(far, record, sc.CATCH, term) is far
