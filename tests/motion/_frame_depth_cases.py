"""Deterministic emitter -> pump -> wire-bytes cases for the frame-depth tests.

``wire_cases()`` is what tests/motion/data/fw54_3knot_wire_golden.json was
captured from at commit f39fcb7d (the FW 54 firmware unit, before the host
emitter/pump learned depth): the emitter's frames through a fresh real
``SetpointPump`` and ``Setpoint.pack()``. A fresh pump per frame keeps the
rate gate and the torque ramp out of the comparison (first frame, ramp 0).
"""
from __future__ import annotations

import numpy as np

import jugglebot.hardware_config as hw
from jugglebot.motion.geometry import StewartGeometry
from jugglebot.motion.trajectory import HoldPlan, KnotEmitter, TrajectoryLimits
from jugglebot.motion.trajectory import planner
from jugglebot.motion.trajectory.cycle_plan import CyclePlan
from teensy_link.setpoint_pump import SetpointPump

DT = 0.025
NEUTRAL = np.array([0.0, 0.0, 170.0, 0.0, 0.0, 0.0])


def _cubic(t, c):
    a, b, cc, d = c
    return a + b * t + cc * t ** 2 + d * t ** 3, b + 2 * cc * t + 3 * d * t ** 2


def cycle_plan(n: int = 17) -> CyclePlan:
    t = np.arange(n, dtype=float) * DT
    coeffs = [(0.0, 40.0, -30.0, 8.0), (0.0, -25.0, 18.0, -5.0),
              (170.0, 6.0, -4.0, 1.0), (0.0, 0.05, -0.04, 0.01),
              (0.0, -0.03, 0.02, -0.006), (0.0, 0.0, 0.0, 0.0)]
    pose = np.empty((n, 6))
    vel = np.empty((n, 6))
    for i, c in enumerate(coeffs):
        pose[:, i], vel[:, i] = _cubic(t, c)
    hr, hv = _cubic(t, (5.0, 3.0, -2.0, 0.5))
    return CyclePlan(pose, vel, hr, hv, DT, catch_k=7)


def move_plan(geom):
    state0 = (np.array([12.0, -8.0, 176.0, 0.0, 0.0, 0.0]),
              np.zeros(6), np.zeros(6))
    return planner.build_return_to_neutral(
        state0, NEUTRAL, 2.0, TrajectoryLimits.from_config(hw), geom)


def fresh_pump(**kw):
    return SetpointPump(mm_to_rev=hw.GEOM_MM_TO_REV,
                        max_step_rev=hw.JB_OP_MAX_POSITION_STEP_REV,
                        torque_ff_enabled=True, hand_ff_gain=0.5, **kw)


def wire_cases(emitter_kw=None):
    """[(name, bytes)] — frames at taus incl. the plan's tail and past its end."""
    geom = StewartGeometry()
    emit = KnotEmitter(geom, **(emitter_kw or {}))
    cyc = cycle_plan()
    cases = []
    for name, plan, taus in (
            ('hold', HoldPlan(NEUTRAL), (0.0, 0.3)),
            ('move', move_plan(geom), (0.0, 0.5, 1.0, 1.9, 2.5)),
            ('cycle', cyc, (0.0, 0.1, 0.3, cyc.total_duration - 0.04,
                            cyc.total_duration - 0.01, cyc.total_duration + 0.2))):
        for j, tau in enumerate(taus):
            frame = emit.frame(plan, tau, j, knot_epoch_us=1_700_000_000_000_000 + j * 25_000)
            sp, reason = fresh_pump().build(frame, t_origin_us=7)
            assert reason is None, (name, tau, reason)
            cases.append(('%s@%g' % (name, tau), sp.pack()))
    return cases
