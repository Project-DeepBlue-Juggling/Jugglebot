"""I-LEVEL-7 (owner, 2026-12-11): a Level human Catch goal's RETURN REST
carries no Banking.

The RETURN REST (the move back to the wait Site after each Catch, the Cup
empty) of a Level goal used to be planned with default Banking
(``rest_tilt=None``): the Platform banked the empty Cup by 0.6 to 1.7 deg and
removed it in the last ~0.2 s, for Leg jerk up to half the Sitting limit. It
now ends at an EXPLICIT level target (``_hc_rest_schedule(...,
level_target=True)``, on the wire ``rest_tilt_set`` True with zeros), the
smooth slew the closing level REST already flies, over the same period.

Replayed here on the recorded lobs of 2026-12-09 (Level gate, receive mode,
Banking on the CATCH) and on a seed in a far levelling frame (I-LEVEL-4):

* the REST's attitude never moves from a Level CATCH terminal (bound
  1e-12 rad), and its knot 0 is the CATCH terminal bit for bit;
* it ends on EXACTLY the pose the banked REST ended on, so the next CATCH's
  seed is unchanged;
* its Leg acceleration and jerk peaks are below the banked REST's;
* a RETURN spliced inside the CATCH (residual Banking and tilt rate on the
  seed) still plans, opens at the seed's pose bit for bit and its rate to the
  carried-slew tolerance, and ends Level at rest.

The node side (the wire request) is pinned in
``tests/ros/test_skill_node_human_catch_tilt.py``; the policy's switch in
``::test_level_return_is_the_level_non_adaptive_goal`` below.
"""
from __future__ import annotations

import dataclasses

import numpy as np
import pytest

from sim import human_catch_gate as g
from jugglebot.motion import levelling
from jugglebot.motion import unified_cycle as uc
from jugglebot.motion.skills import executor as ex
from jugglebot.motion.skills import human_catch as hcp
from jugglebot.motion.skills import schedule as sc
from jugglebot.motion.skills import segments as sg

LOBS = 'sim/human_catch_lobs_2026-12-09.json'
#: the node's RETURN period: max(return_s 1.0, floor_lift_s 1.5) for a Hand
#: already at rest (`skill_node._hc_service` RETURNING branch)
PERIOD_S = 1.5
#: the attitude bound of a Level RETURN REST from a Level CATCH terminal
ATT_BOUND_RAD = 1e-12
LEVEL = (0.0, 0.0)


def _catches(n):
    """The first ``n`` planned Level CATCHes of the 2026-12-09 lobs, each
    re-planned from its seed on its own clock (the gate's RETURN recipe)."""
    gate = g.HumanCatchGate(limits=g.SITTING_LIMITS)
    cap = {}
    real_check, real_compile = ex.check_segment, sc.compile_human_catch

    def check(record, seed, kind, term, t_abs, **kw):
        cap['seed'], cap['term'] = seed, term
        return real_check(record, seed, kind, term, t_abs, **kw)

    def compile_(*a, **kw):
        out = real_compile(*a, **kw)
        cap['sk'] = out.skills[0]
        return out
    segs = []
    with pytest.MonkeyPatch.context() as mp:
        mp.setattr(g.ex, 'check_segment', check)
        mp.setattr(g.sc, 'compile_human_catch', compile_)
        for lob in g.load_lobs(LOBS):
            if gate.check(lob).code != 'OK':
                continue
            sk, seed, term = cap['sk'], cap['seed'], cap['term']
            t0 = float(sk.dispatch_s()) + float(sk.lead_s)
            segs.append(sg.plan_segment(
                sc.CATCH, seed, dataclasses.replace(
                    term, t_land_s=float(term.t_land_s) - t0),
                gate.cfg, gate.limits, gate.geom))
            if len(segs) == n:
                break
    return gate, segs


def _return(gate, seed, tilt, **kw):
    term = sg.RestTerminal(rest_site_mm=gate.wait_rest_mm(),
                           t_rest_s=PERIOD_S, tilt=tilt, holds_ball=False,
                           **kw)
    return sg.plan_segment(sc.REST, seed, term, gate.cfg, gate.limits,
                           gate.geom)


@pytest.fixture(scope='module')
def catches():
    return _catches(4)


def test_a_level_return_rest_carries_no_banking(catches):
    gate, segs = catches
    assert len(segs) == 4
    for seg in segs:
        end = np.asarray(seg.plan.pose[-1], dtype=float)
        # a Level CATCH ends Level (its Banking is removed inside the CATCH)
        assert np.hypot(*end[3:5]) == 0.0
        seed = g._terminal(seg)
        new = _return(gate, seed, LEVEL)
        old = _return(gate, seed, None)
        pose = np.asarray(new.plan.pose, dtype=float)
        # no attitude change over the whole REST
        assert np.max(np.abs(pose[:, 3:5] - pose[0, 3:5])) <= ATT_BOUND_RAD
        assert np.max(np.abs(np.asarray(new.plan.pose_vel)[:, 3:5])) \
            <= ATT_BOUND_RAD
        # the handover: knot 0 is the CATCH terminal bit for bit, at rest
        assert np.array_equal(pose[0], end)
        assert np.array_equal(np.asarray(new.plan.pose_vel)[0], np.zeros(6))
        assert new.plan.hand_rev[0] == pytest.approx(seg.plan.hand_rev[-1],
                                                     abs=1e-12)
        # the arrival: exactly where the banked REST arrived (the next
        # CATCH's seed is unchanged), and at rest
        assert np.array_equal(pose[-1], np.asarray(old.plan.pose[-1]))
        assert np.max(np.abs(np.asarray(new.plan.pose_vel)[-1])) < 1e-9
        # gentler: today's banked REST at least as high in acc and jerk
        rn, ro = new.meta.report, old.meta.report
        assert rn.peak_leg_acc_mmps2 < ro.peak_leg_acc_mmps2
        assert rn.peak_leg_jerk_mmps3 < ro.peak_leg_jerk_mmps3


def _corr(res):
    off = (-0.0030701, 0.0119407)
    return levelling.correction_from_offset(off[0] + res[0], off[1] + res[1])


def test_a_level_return_from_a_far_frame_slews_only_the_frame_difference(
        catches):
    """I-LEVEL-4 with the level target: the seed is re-framed at the wait
    Site, so the Platform's commanded attitude slews by the frame difference
    alone (a smoothstep, gated with the REST), knot 0 stays the seed's float,
    and the REST ends level in the Site's frame, where the banked REST ends."""
    gate, segs = catches
    far = _corr((-0.003341, -0.002485))
    # the CATCH ended Level in ITS frame: gravity-level, mapped to the plan
    end = np.asarray(segs[0].plan.pose[-1], dtype=float).copy()
    end[3:5] = uc._tilts_to_plan(np.zeros((1, 2)), far)[0]
    source = (-0.0030701, 0.0119407, '2026-08-10-3bf7964f')
    seed = uc.CycleState.at_rest(end, float(segs[0].plan.hand_rev[-1]),
                                 levelling_correction=far,
                                 levelling_source=source)
    site = (_corr((0.000072, 0.000148)), source)
    out = {}
    for name, tilt in (('level', LEVEL), ('bank', None)):
        term = sg.RestTerminal(rest_site_mm=gate.wait_rest_mm(),
                               t_rest_s=PERIOD_S, tilt=tilt,
                               holds_ball=False, frame_at_site=True,
                               site_frame=site)
        record, res, _seg = ex.install_segment(
            None, seed, sc.REST, term, 0.0, cfg=gate.cfg,
            limits=gate.limits, geom=gate.geom)
        assert res.accepted, res.message
        out[name] = np.asarray(record.plan.pose, dtype=float)
    pose = out['level']
    assert np.array_equal(pose[0], end)
    start_g, _ = uc._seed_tilt_pins(
        dataclasses.replace(seed, levelling_correction=site[0]), site[0])
    gap = float(np.hypot(*start_g))
    assert 0.0 < gap < 0.01                      # a frame difference only
    end_g = uc._tilt_to_gravity(pose[-1][3:5], site[0])
    assert np.hypot(*end_g) < 1e-9
    # the attitude never leaves the slew between the two frames
    att = np.array([np.hypot(*uc._tilt_to_gravity(p[3:5], site[0]))
                    for p in pose])
    assert att.max() <= gap * (1.0 + 1e-6)
    assert np.allclose(pose[-1], out['bank'][-1], rtol=0.0, atol=1e-9)


@pytest.mark.parametrize('dk', [2, 4, 8])
def test_a_return_spliced_inside_the_catch_is_continuous_and_ends_level(
        catches, dk):
    """A RETURN dispatched while the CATCH still streams is a splice: the
    seed carries residual Banking and a tilt rate. The level slew opens at
    the seed's pose bit for bit and at its rate (I-PLAN-11's carried slew,
    to 0.05 mm/s or mrad/s of the knot-0 difference), plans at the Sitting
    limits, and ends Level at rest."""
    gate, segs = catches
    for seg in segs:
        dt = float(seg.plan.dt)
        k = int(round(float(seg.event_t_s) / dt)) + dk
        if k >= len(seg.plan.pose) - 1:
            continue
        st = uc.state_at_knot(seg.plan, seg.meta, k)
        new = _return(gate, st, LEVEL)
        pose = np.asarray(new.plan.pose, dtype=float)
        vel = np.asarray(new.plan.pose_vel, dtype=float)
        assert np.array_equal(pose[0], np.asarray(st.pose, dtype=float))
        assert np.max(np.abs(vel[0] - np.asarray(st.pose_vel))) < 0.05
        assert np.hypot(*pose[-1][3:5]) == 0.0
        assert np.max(np.abs(vel[-1])) < 0.05


def test_level_return_is_the_level_non_adaptive_goal():
    assert hcp.HumanCatchPolicy().level_return is True
    assert hcp.HumanCatchPolicy(banking_scale=0.0).level_return is True
    assert hcp.HumanCatchPolicy(tilt_deg=8.0).level_return is False
    # the adaptive goal is left as it was (I-LEVEL-5), even at zero attitude
    assert hcp.HumanCatchPolicy(adaptive_tilt=True).level_return is False
    assert hcp.HumanCatchPolicy(tilt_deg=8.0,
                                adaptive_tilt=True).level_return is False
    assert 'RETURN REST level, no Banking' in \
        hcp.HumanCatchPolicy().attitude_text()
    for pol in (hcp.HumanCatchPolicy(tilt_deg=8.0),
                hcp.HumanCatchPolicy(adaptive_tilt=True)):
        assert 'RETURN REST level' not in pol.attitude_text()
