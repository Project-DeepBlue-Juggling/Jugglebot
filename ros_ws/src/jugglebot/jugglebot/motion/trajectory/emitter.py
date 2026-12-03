"""KnotEmitter — samples a plan and assembles one ``make_setpoint_command`` frame.

Each 40 Hz tick, the emitter samples the active plan at ``(tau, tau+dt, tau+2·dt)``
(``dt`` = 25 ms, the fixed firmware ``SEGMENT_T_S``), runs the IK chain on each
sample, and assembles the exact ``make_setpoint_command`` field set ``HardwarePlant``
sent before it was removed 2026-09-01 (tag mpc-final) — so the whole validated
:5557 → ``SetpointPump`` → Teensy-Hermite chain accepts our frames unchanged
(the "emitter envelope is byte-compatible with ``HardwarePlant`` by
construction" invariant, which outlives the removal: the pump still enforces
that field set).

Field mapping (as ``controller/hardware_plant.py::command`` sent it, preserved
at tag mpc-final):
  * ``ext_mm``      = IK(pose@tau)                         — STOW-relative leg ext (mm)
  * ``pose_6dof``   = pose@tau                             — [x,y,z,rx,ry,rz] (mm, rad)
  * ``motor_rev``   = ext_mm × GEOM_MM_TO_REV              — **no stow offset** (0 ext = 0 rev),
    byte-for-byte the convention ``HardwarePlant`` used (hardware_plant.py:413
    at that tag). ``SetpointPump`` takes this verbatim as the Teensy-side
    ``u0`` knot.
  * ``vel_mm_s``    = J(pose) · twist@tau                  — leg extension rates (mm/s); the
    pump SAFETY-rejects a frame without a finite velocity, so this is always sent.
  * ``acc_mm_s2``   = J·accel + J̇·twist                    — leg extension accels (mm/s²);
    the Teensy Mode-1 Hermite ignores accel, but it is carried for HardwarePlant
    field-set parity (and used by the diagnostics peak tracker in later phases).
  * ``cmd_next_mm`` = IK(pose@tau+dt)                      — the u1 lookahead knot.
  * ``cmd_next2_mm``= IK(pose@tau+2·dt)                    — the u2 knot (sets the Hermite
    endpoint velocity v1 = (u2−u1)/T; C1 across segment joins).
  * ``torque_Nm``   = gravity (+ optional platform-inertia) feedforward — **TRUE Nm**,
    extension-positive, from :class:`~jugglebot.motion.torque_ff.LegTorqueFeedforward`.
    **Exact zeros unless ``dynamics.torque_ff_enabled`` is set** (shipped: true
    since 2026-07-16), in
    which case this field is byte-identical to the pre-feature ``np.zeros(6)``.
    The clamp / Kt wire scale / ramp-in are NOT applied here — they live at the single
    wire enforcement point, ``teensy_link/setpoint_pump.py``.

The 7th channel (2026-09-01, unified-7dof-planner Phase 2)
----------------------------------------------------------
A plan that carries a hand track — detected via the :class:`CyclePlan` contract's
``hand_at(t) → (rev, rev_s)`` surface — additionally emits, with the SAME
lookahead discipline as the legs (τ, τ+dt, τ+2·dt):

  * ``hand_rev`` / ``hand_vel_rps``  = ``hand_at(τ)``       — the u0/v0 hand knot
  * ``hand_next_rev`` / ``hand_next_vel_rps`` = ``hand_at(τ+dt)`` — u1 + exact v1
  * ``hand_next2_rev`` / ``hand_next2_vel_rps`` = ``hand_at(τ+2·dt)`` — the u2
    knot + exact v2 (C2FF spec, 2026-09-14; fills the wire's ``HAS_V2`` array
    exactly as ``hand_next_vel_rps`` fills ``HAS_V1``)
  * ``hand_acc_rps2`` = ``hand_accel_at(τ)``                — the plan's hand
    ACCELERATION at u0 (observability / cross-check only — the wire's
    ``accel[6]``; torque is computed in firmware from the emitted curve, not
    from this field). Requires ``CyclePlan.hand_accel_at`` (added alongside
    ``hand_at``); a duck-typed plan with ``hand_at`` but no ``hand_accel_at``
    gets ``0.0`` rather than a crash.
  * ``vel_next_mm_s`` = J(pose@τ+dt) · twist@τ+dt           — the legs' exact
    u1-knot extension rates for ``v1[0:6]``, reusing the Jacobian ``_ik(pose1)``
    already computes (one extra matrix-vector product; no extra IK).
  * ``vel_next2_mm_s`` = J(pose@τ+2dt) · twist@τ+2dt        — the legs' exact
    u2-knot extension rates for ``v2[0:6]``, the same way, off ``_ik(pose2)``.

Legacy plans (no ``hand_at``) emit NONE of the eight new keys — the frame is
byte-identical to the pre-Phase-2 emitter (pinned against the captured v5
fixtures), and ``make_setpoint_command``'s absent-when-None rule scrubs any stale
hand key from a reused ``out=`` dict when the active plan stops carrying a
hand track mid-stream.

``knot_epoch_us`` (C2FF spec, 2026-09-14) is the one exception: it rides on
EVERY frame, hand track or not, because it stamps the wall-clock instant of
this frame's own knot time — not a hand fact. The caller passes it in (this
module owns no clock); ``None`` (the default) omits it exactly like every
other optional key.

**The lead, and what ``tau`` means here (C2FF spec).** Before 2026-09-14 the
emitter sampled at the wall-clock instant it happened to run
(``tau = now - t0``) and the firmware played each frame at UDP ARRIVAL — an
off-knot sample stamped with no play-time authority of its own. Now
``trajectory_node``'s emitter loop targets an absolute knot ``T = t_k + L``
(``L = trajectory_op.emit_lead_knots × knot_dt_s``) and calls
``frame(plan, T - t0, seq, knot_epoch_us=...)``: this module still only ever
samples ``plan.state_at`` at exactly the ``tau`` it is given — the lead and
the epoch stamp are the caller's concern, not this one's.

Frame depth (PROTOCOL 15 / FW 56 (the stall work, formerly called FW 54), 2026-11-29)
---------------------------------------------
A frame carries ``frame_knots`` Knots (default 3, ``trajectory_op.frame_knots``),
u0..u[N-1] at ``tau + k*dt``. Knots 3..N-1 are produced by exactly the Knot 0-2
path (the same ``plan.state_at`` / ``hand_at`` sample, the same ``_ik`` and the
same ``twist_to_leg_velocities`` exact-velocity matvec on the J ``_ik`` already
paid for -- no differencing). A Knot past the end of the plan's record is what
``state_at`` / ``hand_at`` return there: the terminal hold, zero velocity, which
is the rest pose of a rest-terminal Segment (Knots 1-2 have always done this).
They ride in ``cmd_deep_mm`` / ``vel_deep_mm_s`` (``(N-3, 6)``) and
``hand_deep_rev`` / ``hand_deep_vel_rps`` (``(N-3,)``), with ``frame_knots`` and
``committed_knots`` themselves sent only when the configured depth is not 3/3,
so a default-depth frame is byte-identical to the pre-depth frame.

Pure Python + numpy (imports ``jugglebot.motion.ipc.make_setpoint_command`` for the
exact field set — a pure dict builder, no ZMQ/UDP transport). No repo-root imports.
"""

from __future__ import annotations

import numpy as np

import jugglebot.hardware_config as _hw
from jugglebot.motion.ik_solver import (
    accel_to_leg_accels,
    compute_jacobian,
    pose_to_leg_lengths,
    rotvec_to_rot_matrix,
    twist_to_leg_velocities,
)
from jugglebot.motion.ipc import make_setpoint_command
from jugglebot.motion.torque_ff import LegTorqueFeedforward

KNOT_DT_S = 0.025    # fixed 40 Hz knot spacing (firmware SEGMENT_T_S)

#: Configured frame depth (``trajectory_op.frame_knots`` / ``committed_knots``),
#: validated by ``config/generate_config.py`` and again here.
FRAME_KNOTS = int(_hw.JB_TRAJ_FRAME_KNOTS)
COMMITTED_KNOTS = int(_hw.JB_TRAJ_COMMITTED_KNOTS)
MIN_FRAME_KNOTS = 3      # the FW 53 frame: u0, u1, u2
MAX_FRAME_KNOTS = 7      # u0..u6, the wire's Setpoint depth


def check_depth(frame_knots: int, committed_knots: int) -> None:
    """Raise ``ValueError`` for a depth the wire cannot carry."""
    if not MIN_FRAME_KNOTS <= frame_knots <= MAX_FRAME_KNOTS:
        raise ValueError('frame_knots=%r: must be in [3, 7]' % (frame_knots,))
    if not 2 <= committed_knots <= frame_knots:
        raise ValueError('committed_knots=%r: must be in [2, frame_knots=%d]'
                         % (committed_knots, frame_knots))


class KnotEmitter:
    """Stateless (per-frame) sampler: plan + time → ``make_setpoint_command`` dict.

    Args:
        geom: :class:`StewartGeometry`.
        knot_dt_s: knot spacing (fixed 40 Hz; matches firmware ``SEGMENT_T_S``).
        torque_ff: injected :class:`LegTorqueFeedforward` (tests / ablation);
            built from ``hardware_config`` when None — which, in the shipped
            config, is the DISABLED feedforward that emits exact zeros.
        frame_knots / committed_knots: the frame depth; ``None`` reads the
            configured ``trajectory_op`` values (default 3 and 3).
    """

    def __init__(self, geom, knot_dt_s: float = KNOT_DT_S,
                 torque_ff: LegTorqueFeedforward | None = None,
                 frame_knots: int | None = None,
                 committed_knots: int | None = None):
        self.frame_knots = FRAME_KNOTS if frame_knots is None else int(frame_knots)
        self.committed_knots = (COMMITTED_KNOTS if committed_knots is None
                                else int(committed_knots))
        check_depth(self.frame_knots, self.committed_knots)
        self._geom = geom
        self._dt = float(knot_dt_s)
        self._mm_to_rev = np.asarray(geom.mm_to_rev, dtype=float)
        self._torque_ff = (torque_ff if torque_ff is not None
                           else LegTorqueFeedforward(geom))

    def _ik(self, pose: np.ndarray):
        """pose → (ext_mm, pos, rot, J)."""
        pos = np.asarray(pose[:3], dtype=float)
        rot = rotvec_to_rot_matrix(np.asarray(pose[3:6], dtype=float))
        ext = pose_to_leg_lengths(pos, rot, self._geom)
        J = compute_jacobian(pos, rot, self._geom)
        return ext, pos, rot, J

    def frame(self, plan, tau: float, seq: int, *, out: dict | None = None,
              knot_epoch_us: int | None = None) -> dict:
        """Build one ``make_setpoint_command`` dict for plan time ``tau`` (seconds).

        ``tau`` is the time since the active plan was installed, i.e. this
        frame's u0 knot is plan time ``tau`` — the CALLER (``trajectory_node``)
        is responsible for choosing ``tau = T - t0`` for whatever knot time
        ``T`` it wants on the wire (the C2FF spec's ``T = t_k + L`` lead, or a
        bare ``now - t0`` for a caller with no lead). ``seq`` is the monotonic
        frame counter. ``knot_epoch_us`` is the CLOCK_REALTIME microsecond
        stamp of ``T`` (the filtered perf->wall offset applied by the caller,
        not computed here — this module has no clock of its own); passed
        through verbatim onto every frame, hand track or not, since the
        scheduled-clock design applies to all 7 lanes. Returns the dict
        (values are ndarrays; the ipc ``_pack`` default handler converts them
        to lists on the wire).
        """
        dt = self._dt
        pose0, twist0, accel0 = plan.state_at(tau)
        pose1, twist1, _ = plan.state_at(tau + dt)
        pose2, twist2, _ = plan.state_at(tau + 2.0 * dt)

        ext0, pos0, rot0, J0 = self._ik(pose0)
        ext1, pos1, rot1, J1 = self._ik(pose1)
        ext2, pos2, rot2, J2 = self._ik(pose2)

        leg_vel = twist_to_leg_velocities(twist0, pos0, rot0, self._geom, J=J0)
        leg_acc = accel_to_leg_accels(accel0, twist0, pos0, rot0, self._geom,
                                      J=J0)
        motor_rev = ext0 * self._mm_to_rev

        # Feedforward torque (TRUE Nm, extension-positive). Exact zeros when the
        # feature is off, so the OFF path is byte-identical to the pre-feature
        # np.zeros(6). J0 and leg_acc are handed over so the FF re-uses the
        # Jacobian and leg accelerations we already paid for.
        torque_ff = self._torque_ff.compute(
            pos0, rot0, twist0, accel0, J=J0, leg_acc_mm_s2=leg_acc)

        # ── 7th channel: only for a plan that carries a hand track (the
        # CyclePlan contract). Legacy plans emit NO hand keys — the None
        # defaults below make make_setpoint_command scrub them from a reused out=
        # dict, so a stale hand key can never leak into a legacy frame.
        #
        # Exact leg v1 / v2 (the u1- and u2-knot extension rates, one matvec
        # each on the J already computed by _ik(pose1) / _ik(pose2)) go on
        # EVERY frame, hand track or not (C2FF, 2026-09-14, owner decision 2:
        # all 7 lanes on the stamped clock). The pump sets HAS_SCHED only on a
        # full knot set, so a hold / move / descent that omitted them would
        # drop the LEGS back to arrival-phase playback at every hand-off from
        # a skill chain — a phase step, and a mode flip the firmware counts.
        vel_next = twist_to_leg_velocities(twist1, pos1, rot1, self._geom,
                                           J=J1)
        vel_next2 = twist_to_leg_velocities(twist2, pos2, rot2, self._geom,
                                            J=J2)
        # Deep knots u3..u[N-1] (PROTOCOL 15): the same sample + IK + exact
        # velocity as Knots 1-2, one more matvec each. Empty at the default 3.
        n_deep = self.frame_knots - MIN_FRAME_KNOTS
        deep_kwargs = {}
        if n_deep:
            deep_ext = np.empty((n_deep, 6))
            deep_vel = np.empty((n_deep, 6))
            for i in range(n_deep):
                posek, twistk, _ = plan.state_at(tau + (i + 3.0) * dt)
                extk, posk, rotk, Jk = self._ik(posek)
                deep_ext[i] = extk
                deep_vel[i] = twist_to_leg_velocities(
                    twistk, posk, rotk, self._geom, J=Jk)
            deep_kwargs = dict(cmd_deep_mm=deep_ext, vel_deep_mm_s=deep_vel)
        if (self.frame_knots, self.committed_knots) != (MIN_FRAME_KNOTS,
                                                         MIN_FRAME_KNOTS):
            deep_kwargs['frame_knots'] = self.frame_knots
            deep_kwargs['committed_knots'] = self.committed_knots
        hand_kwargs = {}
        hand_at = getattr(plan, 'hand_at', None)
        if hand_at is not None:
            h0_rev, h0_vel = hand_at(tau)
            h1_rev, h1_vel = hand_at(tau + dt)
            h2_rev, h2_vel = hand_at(tau + 2.0 * dt)
            # Hand acceleration AT u0 (plan time tau, i.e. the frame's own knot
            # time T) — the analytic second derivative of the same Hermite
            # hand_at samples, via CyclePlan.hand_accel_at. Legacy plans have no
            # hand_at (and so never reach this branch); every plan that DOES
            # carry hand_at is a CyclePlan and carries hand_accel_at too, added
            # for exactly this (see cycle_plan.py).
            hand_accel_at = getattr(plan, 'hand_accel_at', None)
            h0_acc = (float(hand_accel_at(tau)) if hand_accel_at is not None
                      else 0.0)
            hand_kwargs = dict(
                hand_rev=float(h0_rev),
                hand_vel_rps=float(h0_vel),
                hand_next_rev=float(h1_rev),
                hand_next2_rev=float(h2_rev),
                hand_next_vel_rps=float(h1_vel),
                hand_next2_vel_rps=float(h2_vel),
                hand_acc_rps2=h0_acc,
            )
            if n_deep:
                hd = [hand_at(tau + (i + 3.0) * dt) for i in range(n_deep)]
                hand_kwargs['hand_deep_rev'] = np.array(
                    [float(h[0]) for h in hd])
                hand_kwargs['hand_deep_vel_rps'] = np.array(
                    [float(h[1]) for h in hd])

        return make_setpoint_command(
            ext_mm=ext0,
            pose_6dof=np.asarray(pose0, dtype=float),
            motor_rev=motor_rev,
            vel_mm_s=leg_vel,
            acc_mm_s2=leg_acc,
            torque_Nm=torque_ff,
            seq=int(seq),
            cmd_next_mm=ext1,
            cmd_next2_mm=ext2,
            knot_epoch_us=knot_epoch_us,
            vel_next_mm_s=vel_next,
            vel_next2_mm_s=vel_next2,
            out=out,
            **hand_kwargs,
            **deep_kwargs,
        )
