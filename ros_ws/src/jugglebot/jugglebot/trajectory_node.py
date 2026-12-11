"""trajectory_node — thin ROS 2 wrapper around the MVP trajectory generator.

The Jetson-side replacement for ``run_mpc.py``'s hot path (Phase 1 of
``plans/archived/mvp-trajectory-bringup.md``). A dedicated 40 Hz emitter thread
streams ``make_setpoint_command`` knot frames on ZMQ :5557 — the exact seam
``HardwarePlant`` used — which ``teensy_bridge_node``'s ``_SetpointCommandSource``
consumes unchanged, feeding ``SetpointPump`` → the can-hub Teensy's 500 Hz
Hermite. Phase 1 streams only a **hold**: the platform holds the pose measured from
``robot_state`` telemetry, so the first commanded ``u0`` lands inside both the
pump's 0.3 rev step gate and the firmware's 1.0 rev MAX_DEVIATION backstop.

Design (mirrors the discipline of the earlier validated 40 Hz command path):
  * **Dedicated emitter thread** (not an rclpy timer): absolute-deadline 40 Hz
    loop on ``perf_counter``; the ZMQ PUB is bound **inside** the thread. Being
    the sole binder of :5557 is the single-producer interlock — a
    bind failure means another process already publishes :5557, and the emitter refuses to start
    (loud error), rather than fighting over the wire.
  * **Always has a plan** — a ``HoldPlan`` once seeded — so stream gaps never
    approach the 250 ms staleness E-STOP (10× margin at 25 ms knots).
  * **Atomic plan install**: every new plan is built from the *current* sampled
    state (``state_at(now)``) so pose/twist/accel are continuous (C2) across swaps.
  * **All motion flows through ``planner`` → ``feasibility.validate``** — the
    ``trajectory/hold`` and ``trajectory/go_home`` services construct plans only
    through the planner, so nothing bypasses the gate.
  * **Defence-in-depth step bound** in the emitter: if ``|Δu0|`` since the last
    shipped frame ever exceeds the per-knot motor step bound times the Knots
    elapsed between the two frames (``_emit_step_knots``, capped at
    ``_emit_step_cap``), the node freezes to a hold at the last good pose
    and logs ERROR (the gate should already prevent this; it is a backstop).

Phase 2 adds the profiled point-to-point move surface: ``trajectory/go_to_pose``
(``GoToPose``, TRAJECTORY mode only — else a loud ``WRONG_MODE`` reject) drives
``planner.build_move`` (full feasibility gate + duration-stretch loop);
``trajectory/set_limits`` (``SetTrajectoryLimits``) is the in-session leg-limit
ramp (each value clamped to its YAML hard ceiling). ``trajectory/status`` is now
the typed ``jugglebot_interfaces/TrajectoryStatus`` (migrated off the Phase-1
``diagnostic_msgs/DiagnosticStatus`` stand-in), and ``trajectory/diagnostics``
publishes the active plan's measured leg peaks + emitter jitter.

Phase 5 adds timed target states: ``trajectory/timed_target`` (``TimedTarget``,
TRAJECTORY mode) reaches a pose at a nominal velocity a RELATIVE ``lead_time_s``
seconds after service receipt (the node anchors the absolute arrival at handler
entry on ``perf_counter``) via ``planner.build_timed`` (a fixed-lead reach — a
too-tight lead is loudly rejected ``TOO_FAST`` with the achievable
``min_duration_s``, never silently slowed). The catch-armed latch gates ``catch/dynamic_target`` through the SAME
``build_catch`` (Phase 7: the tilt-through-seat catch trajectory — a reach to the
receive-tilted catch pose with translational arrival velocity forced to zero, a
small residual tilt rate carried through the seat, then a literal quiescent hold;
Phase 5 routed the catch through ``build_timed``, a reach-only plan that parked the
tilted rim at contact) plus a reach-freeze window that ignores late target jitter,
and ``trajectory/target_feedback`` carries the accept/reject decision to
``catch_coordinator_node`` (which drives its feasibility blacklist). Both timed
paths supersede an in-flight plan with a C2 replan: ``build_timed`` is gated by the
fast ``validate_follow``, so a supersede installs shortly after its seed sample —
single-digit ms typical, guard-bounded (install-continuity rejects ``STALE_STATE`` on
a drift > 0.06 rev), worst case tens of ms with an appended stop-stretch (no ``BUSY``
restriction — that guard exists only on the ~377 ms ``go_to_pose`` path). Every
timed surface is perf-domain: the ``timed_target`` service carries a relative
lead anchored at handler entry, and the catch path's arrival arrives already
perf-domain from ``catch_coordinator_node`` — no ROS-clock crossing remains
(the retained ``_ros_time_to_perf`` offset plumbing currently has no consumer).

**Armed-mode-exit is a sharp edge (Phase 1).** Leaving the streaming mode set
while the bridge is ARMED stops the emitter publishing (``_streaming=False``), so
the bridge stops receiving frames and latches an ``SETPOINT_STALE`` E-STOP within
250 ms. Always **disarm** (``set_setpoint_output false``) before changing the
control mode away from a streaming mode. The structural fix — coupling mode-exit
to an auto-disarm — is deferred to Phase 2 (orchestrator wiring).
"""

from __future__ import annotations

import dataclasses
import math
import os
import sys
import threading
import time
import traceback

import numpy as np

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.logging import LoggingSeverity
from rclpy.node import Node

from jugglebot import emit_tick_instruments as _eti
from jugglebot import gc_probe as _gc_probe_mod

from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import Trigger
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from geometry_msgs.msg import Point, Pose, Quaternion
from jugglebot_interfaces.msg import (
    PlatformPoseCommand,
    RobotState,
    TargetFeedback,
    TrajectoryStatus,
)
from jugglebot_interfaces.srv import (
    GoToPose,
    InstallSegment,
    LevelledActivateTargets,
    SetTrajectoryLimits,
    TimedTarget,
)

import jugglebot.hardware_config as hw
from jugglebot import clock_offset
from jugglebot import cover_text as _cover_text
from jugglebot import stream_tuning as _tuning
from jugglebot.motion.geometry import StewartGeometry
from jugglebot.motion.ik_solver import (
    leg_lengths_to_pose,
    pose_to_leg_lengths,
    quat_to_rot_matrix,
    rot_matrix_to_quat,
    rot_matrix_to_rotvec,
    rotvec_to_rot_matrix,
    twist_to_leg_velocities,
)
from jugglebot.motion.ipc import SetpointCommandPub
from jugglebot.motion import blas_threads
from jugglebot.motion import levelling
from jugglebot.motion import tilt_map
from jugglebot.motion.trajectory import (
    HoldPlan,
    KnotEmitter,
    LeanShaper,
    TargetFollower,
    TrajectoryInfeasible,
    TrajectoryLimits,
    TrajectoryPlan,
)
from jugglebot.motion.trajectory import feasibility as feas
from jugglebot.motion.trajectory import planner
from jugglebot.motion import unified_cycle as uc
from jugglebot.motion.trajectory.cycle_plan import CyclePlan
from jugglebot.motion.trajectory.stream_handoff import StreamHandoff
from jugglebot.motion.skills import bump as sk_bump
from jugglebot.motion.skills import executor as sk_exec
from jugglebot.motion.skills import magazine_throw as sk_magazine
from jugglebot.motion.skills import schedule as sk_sched
from jugglebot.motion.skills import segments as sk_seg
from jugglebot.motion.skills import solver_worker as sk_solver
from jugglebot.motion.skills.schedule import ball_label

# The control mode in which explicit move services (go_to_pose) are accepted. In
# any other streaming mode (STANDBY holds; SPACEMOUSE has its own command
# source) a go_to_pose is rejected WRONG_MODE — loudly, never silently — so the
# operator can never drive a scripted move from a mode that isn't expecting one.
_MOVE_MODE = 'TRAJECTORY'

#: A clock-offset refresh step at or above this (us) is a WARN; below, DEBUG
#: (`_refresh_clock_offset`).
_CLOCK_STEP_WARN_US = 100.0

# Emitter wake-gap WARN threshold (ms).  Derived when the can-bridge firmware
# covered a lane for 2 knots x 25 ms + 20 ms grace = 70 ms before it STOPped: a
# wake gap of 70 - 25 (one knot) = 45 ms meant the next knot was already late
# enough that a further hiccup is fatal.  FW 44 (2026-11-18) made the grace per
# group: the legs 30 ms (cover 80 ms), the Hand still 20 ms (70 ms), and its
# fast-upstroke C1 stop still fires at 50 + 14 = 64 ms, so 45 is unchanged.  Evaluated on
# the diagnostics timer, never in the emitter thread.
EMIT_GAP_WARN_MS = 45.0

# Service-level rejection codes (NOT feasibility-enum members — those describe a
# *plan*; these describe the *node's acceptance state*). They live beside
# _MOVE_MODE because, like WRONG_MODE, they are properties of the service surface,
# not of any plan the gate reasons about.
#   BUSY — a go_to_pose arrived while a move is already in flight. Phase 2 accepts
#   moves only FROM a hold; interrupting an in-flight move (supersede) lands with
#   Phase 3 (SpaceMouse follower) / Phase 5 (timed targets). This restriction is
#   temporary and is lifted by those phases.
#   FROZEN — a catch/dynamic_target arrived inside the reach-freeze window, so the
#   committed catch reach is held and the late target ignored. Reported to the
#   coordinator so it neither treats the target as accepted nor counts it as a
#   feasibility rejection (it is not a property of any plan the gate reasons about).
_BUSY = 'BUSY'
_FROZEN = 'FROZEN'
#   GUARD_LATCHED — a move/target arrived while a Teensy guard E-STOP is latched
#   (FIX 1). Command advancement is frozen at the measured hold until CLEAR_ERRORS,
#   so any advancing service is refused loudly rather than jumping u0 back toward a
#   target the suppressed legs cannot follow (which is what re-trips the guard).
_GUARD_LATCHED = 'GUARD_LATCHED'
_PLANNER_MODE = 'PLANNER_MODE'   # InstallSegment refusal: unknown request.planner_mode
_CHECK_NOT_SUPPORTED = 'CHECK_NOT_SUPPORTED'   # InstallSegment refusal: check_only on KIND_BUMP
#: InstallSegment refusal (FEAT-77): the request asserts a release shape
#: (``request.release_acc_step``, skill_node's goal latch) other than this
#: node's ``release_acc_step`` parameter. Nothing solved.
_RELEASE_ACC_STEP = 'RELEASE_ACC_STEP'


def _release_acc_step_wire(cfg) -> str:
    """``'true'`` / ``'false'``: ``cfg``'s resolved release shape as the
    wire spells it (``TrajectoryStatus`` / ``InstallSegment``)."""
    return 'true' if sk_seg.release_acc_step_of(cfg) else 'false'


def release_acc_step_refusal(request, cfg) -> str:
    """'' when ``request`` asserts no release shape or the one ``cfg`` plans
    with, else the operator-facing refusal (names ``release_acc_step`` and
    both values). THE one enforcement point that nomination and install
    agree on the shape (FEAT-77): skill_node nominated the Attempt with the
    value it asserts here."""
    raw = str(getattr(request, 'release_acc_step', '') or '')
    if raw == '':
        return ''
    if raw not in ('true', 'false'):
        return ("release_acc_step %r on the request is not 'true' or 'false' "
                '(nothing solved)' % (raw,))
    live = _release_acc_step_wire(cfg)
    if raw == live:
        return ''
    return ('release_acc_step MISMATCH: skill_node nominated this Attempt with '
            'release_acc_step=%s (%s release), trajectory_node now plans with '
            'release_acc_step=%s (%s release) -- nothing solved; end the '
            'Attempt and start the next one (it latches the new value), or set '
            'it back with ros2 param set /trajectory_node release_acc_step %s'
            % (raw, 'step' if raw == 'true' else 'continuous',
               live, 'step' if live == 'true' else 'continuous', raw))


# Control modes in which the node streams a hold. STANDBY is the armed-hold state
# the Phase 1 arming bring-up uses; the active sub-modes are included so streaming
# stays on across the modes later phases drive (TRAJECTORY lands in Phase 2). A
# mode outside this set stops streaming and forces a re-seed on the next entry.
_DEFAULT_STREAM_MODES = ('STANDBY', 'TRAJECTORY', 'SPACEMOUSE', 'GUI')

# Modes in which the SpaceMouse/GUI streaming-target follower (Phase 3) is
# active — the pose-command modes, mirroring mpc_bridge_node._POSE_MODES. In these
# modes the emitter tick drains the latest platform_pose target and replans toward
# it (fast validate_follow gate); other streaming modes hold (STANDBY) or use their
# own command source (TRAJECTORY→go_to_pose; the catch path is gated by the
# catch-armed latch, not a mode — see _svc_arm_catch).
_FOLLOWER_MODES = frozenset({'SPACEMOUSE', 'GUI'})

# Modes that actively COMMAND platform motion (as opposed to STANDBY, which holds).
# Leaving one of these for a non-motion streaming mode (STANDBY) while a move is in
# flight installs a graceful stop — the move is silenced, not left to run on to its
# target (a near-boundary seed that the stop can't yet gate is retried via the
# pending-stop path in _emit_once, not dropped). The catch reach (a build_catch
# 'move' plan) runs in TRAJECTORY under the catch-armed latch; its in-flight
# graceful stops are keyed off the latch EDGES (_svc_arm_catch), not a mode.
_MOTION_MODES = _FOLLOWER_MODES | {'TRAJECTORY'}

_NUM_LEGS = 6

# The hand's index in the wire's motor-state array. The link carries seven axes
# (``teensy_bridge_node._NUM_AXES``); axis 6 is the hand ODrive, in the firmware's
# homed ODrive frame (absolute rev, NO sign flip — the legs are negated, the hand
# is not). Read for the unified cycle's start state only; nothing on the leg path
# looks at it.
_HAND_AXIS = 6

# ── Unified-cycle service-level codes (plan Phase 4) ──────────────────────────
# Properties of the SERVICE surface, not of any plan the gate reasons about — the
# same distinction _BUSY / _FROZEN / _GUARD_LATCHED draw.
#   NO_CYCLE — an EXTEND or REPLAN arrived with no active cycle record to build on.
#   Chaining and splicing are both defined against a plan this node installed and
#   still holds; without one there is nothing whose head could be preserved, and
#   silently promoting the request to a fresh NEW would install a plan from a state
#   the caller never asked about.
_NO_CYCLE = 'NO_CYCLE'
#   IN_MOTION — a MODE_NEW window was asked for over a MOVING machine whose cup
#   acceleration this node cannot honestly answer. A post-release KIND's start
#   state carries the cup acceleration as an EXACT boundary condition, and the only
#   source for it is the running cycle's own cup track (``CycleMeta.cup_plan``,
#   sampled at tau). With no such record — a legacy go_to_pose, a hold, a graceful
#   stop moving the machine — there is nothing to sample: ``pose_accel`` is carried
#   on the state but ``to_cup_state`` never reads it, and differentiating a pose to
#   recover a cup acceleration is exactly the measurement noise the detach-cone rows
#   must not be fed. The refusal names the speeds and the remedy (come to rest, or
#   chain with EXTEND); it never invents the number. Distinct from NO_CYCLE because
#   the caller's mistake is different: NO_CYCLE means "you asked to chain onto
#   nothing", IN_MOTION means "you asked to start fresh on top of something".
_IN_MOTION = 'IN_MOTION'
#   REPLAN_BUDGET — the bounded catch-side replan allowance for this throw window is
#   spent. The replan policy is "plan at commit + BOUNDED catch-side replans" (owner,
#   2026-08-29); an unbounded one is a receding horizon by another name, and a
#   tracker that jitters every cycle would then re-solve until it missed a deadline.
_REPLAN_BUDGET = 'REPLAN_BUDGET'
#   NO_LIVE_CATCH — a tracker landing update named an instant that no catch on the
#   installed plan is still able to make: either no catch mark sits within
#   ``_CYCLE_CATCH_MATCH_S`` of it (the update is about some other ball), or the
#   one that does is already inside the committed head. Distinct from NO_CYCLE
#   ("there is no plan") and from the planner's REPLAN_WINDOW ("the splice does
#   not fit"), because the caller's mistake is neither: the plan is fine and the
#   splice was never attempted — this update simply is not about a catch this
#   plan can still re-aim. Refusing it HERE keeps a ~230 ms seven-channel solve
#   off the single-threaded executor to say so, and — the reason the code exists
#   at all — stops a late update for a SPENT ball being re-aimed onto the NEXT
#   window's catch, which would drag the cup to wherever the last ball ended up.
_NO_LIVE_CATCH = 'NO_LIVE_CATCH'
#   SUPERSEDED_BY_HOLD — a `trajectory/hold` landed while this solve was running,
#   so the plan it produced describes a cycle the operator has already cancelled.
#   Refused AT THE INSTALL, not at entry: the hold can arrive at any point during
#   the ~200-1000 ms solve, so checking early would just move the race. Nothing is
#   wasted that could have been saved — the solve was already committed — and the
#   hold keeps the wire.
_SUPERSEDED_BY_HOLD = 'SUPERSEDED_BY_HOLD'

#   SEGMENT_OWNED — the active CyclePlan was installed by
#   `trajectory/install_segment`, i.e. the SKILL STACK owns this interval, and a
#   `catch/dynamic_target` re-aim of it is refused before any solve.
#
#   MEASURED defect (2026-09-16, `temp/logs/launch_r2gate_20260916_1416.log`):
#   the skill stack publishes a throw announcement, `ball_tracker_node` picks the
#   ball up, `catch_coordinator_node` starts publishing `catch/dynamic_target` at
#   its 100 Hz tracker rate — and every one of those updates was routed into
#   `_replan_cycle_from_target` against a SKILL-STACK plan, where `replan_tail`
#   refused it `REPLAN_WINDOW` (the segment chain's carried release sits ahead of
#   every splice the re-aim can take). 160 refusals across two 4-throw attempts,
#   89 and 71, each one an ERROR line. The refusals themselves were cheap
#   (`replan_tail` checks its two bounds before the QP — the observed 5-25 ms
#   spacing is the publisher's, not a solve's), but they were an unreadable log
#   and 160 needless service callbacks on the single-threaded executor that
#   `install_segment` shares.
#
#   Refusing HERE rather than in the planner is the point: the skill stack AIMS
#   ITS OWN CATCHES (`skills.executor` AIM_SCHEDULE — from the landing the throw
#   was COMMANDED to achieve, deliberately not from the tracker), so a
#   tracker-driven re-aim of a segment plan is not a tight fit that failed, it is
#   a request from a layer that no longer has authority over this interval. The
#   legacy path keeps its re-aim exactly as before: the code fires only when the
#   owner is `_OWNER_SEGMENT`.
_SEGMENT_OWNED = 'SEGMENT_OWNED'

#: Refusal code when the segment-solver worker cannot answer (starting, dead,
#: hung, wrong tree, down after its one restart).  Defined in
#: ``motion/skills/solver_worker.py`` (pure Python); re-exported here so the
#: node's callers name it from the module that returns it.  NOT aim-dependent:
#: ``executor._aim_dependent_refusal`` is False for it.
SOLVER_UNAVAILABLE = sk_solver.SOLVER_UNAVAILABLE

#: How ``TrajectoryNode`` builds its segment solver when none is injected.
#: PRODUCTION IS THE WORKER PROCESS: ``install_segment``'s 60-206 ms solve must
#: never share an interpreter with the 40 Hz emitter (sitting 7: it starved the
#: emitter 45-57 ms and latched a lane).  ``tests/ros/conftest.py`` monkeypatches
#: THIS NAME to the in-process test double; a test pins that the shipped value
#: is ``WorkerSegmentSolver`` so the double can never become the default.
_default_segment_solver_factory = sk_solver.WorkerSegmentSolver

#: ``_cycle_owner`` values — which install path owns the ACTIVE ``CyclePlan``.
_OWNER_CYCLE = 'cycle'        # trajectory/plan_cycle (superseded FSM path)
_OWNER_SEGMENT = 'segment'    # trajectory/install_segment (the skill stack)

#: Sentinel for `_install`'s `cycle=` kwarg. `None` is a MEANINGFUL value there
#: (a non-cycle install clears the record), so "not supplied" needs its own token.
_UNSET = object()

# How many catch-side replans one throw window may spend (owner, 2026-08-29). Two,
# not one: the first replan absorbs the tracker's initial landing revision, and the
# second the late refinement it makes once the ball is past apex. A third would have
# to splice inside ~0.3 s of touch-down, where `replan_tail`'s own measured envelope
# already refuses (LIMIT_JERK at knot 12, LIMIT_ACC at knot 20 of the 1.4 s reference
# cycle) — so the budget stops one short of the region the gate refuses anyway,
# rather than spending a ~250 ms callback to be told no.
_MAX_CYCLE_REPLANS = 2

# Splice lead (s) a tracker-driven replan asks for — how far ahead of NOW the first
# re-solved knot may sit. DERIVED, not chosen: the splice knot is computed at handler
# ENTRY while the install lands at handler EXIT, so the head has to cover the whole
# callback or the plan splices into a knot the emitter has already sent.
#
# MEASURED (2026-09-04, this Jetson, idle, sitting limits 250/3000/150000, 6
# consecutive `replan_tail` calls on the 1.4 s reference cycle): min 178 ms, median
# 180 ms, max 188 ms. 0.30 s is that maximum plus ~60 %, which is the margin a loaded
# executor needs; the plan's own guidance is the same number ("REPLAN lead >= 0.30 s
# before touchdown"). Below it the guarantee "no knot the emitter has sent can move"
# stops being a guarantee and becomes a race.
#
# Erring LONG is doubly right here: `replan_tail`'s own feasible envelope NARROWS as
# the splice knot moves later (measured on the same cycle: knot 4 validates, knot 12
# refuses LIMIT_JERK, knot 20 refuses LIMIT_ACC), so a longer lead splices earlier,
# which is the feasible direction as well as the safe one.
#
# ⚠ COUPLED TO `_CYCLE_CATCH_MATCH_S`, which MUST stay strictly BELOW this value:
# that inequality is what makes a landing update for a ball already caught refuse
# instead of selecting the next window's catch. The derivation is written out at
# that constant; lowering THIS one below 0.25 s breaks it just as surely as
# raising that one.
_CYCLE_REPLAN_LEAD_S = 0.30

# How far a tracker landing update's own predicted arrival may sit from a catch
# mark on the installed plan and still be understood as THAT catch.
#
# WHY A MATCH AT ALL, rather than "the first catch still ahead of now". Once a
# chained plan carries a catch per window, "still ahead" is not enough to name the
# ball: after cycle k's touch-down the tracker keeps seeing ball k — now moving
# WITH the cup, so it clears catch_coordinator's 5 mm movement gate — and one late
# update for it would be re-aimed onto cycle k+1's catch, dragging the cup for the
# NEXT ball to wherever the LAST one ended up. So the update has to say which
# touch-down it means, and `DynamicTargetCommand.arrival_time` already does: it is
# the tracker's live predicted landing for this ball, in the perf domain
# (`catch_coordinator._publish_dynamic_target`).
#
# DERIVED from the throw's own execution error, which is the whole of the honest
# disagreement between "when the tracker says this ball lands" and "when the plan
# committed to catch it". The machine launches FASTER than commanded — measured
# +5…+17 % of plan on every unified throw of the 2026-09-06 sitting
# (`reload_coordinator_node._build_cycle_request`) — and a ballistic time of flight
# is proportional to the take-off speed, so a +17 % release lands +17 % of
# `flight_s` late: +0.136 s at the session's nominal 0.8 s flight, +0.102 s at the
# sim gate's 0.6 s. 0.25 s is that worst case plus the tracker's own late
# refinement and the ROS→perf crossing, and it stays comfortably under HALF the
# shortest beat the planner can fly (the sim gate's measured 1.4 s STEADY floor —
# a 1.0 s window refuses LIMIT_JERK, `sim/unified_gate.py:240-244`), so two
# catches of one plan can never both be candidates. The selection is nearest-mark
# anyway, so the bound's job is only to REJECT an update that names no catch this
# plan makes — a corrupt track, or a second ball. Under unified nothing else
# filters those: catch_coordinator's own announced-landing guard
# (`_arm_landing_window_ok`) gates the hand arm, which unified never dispatches.
#
# ⚠ COUPLED TO `_CYCLE_REPLAN_LEAD_S`, and the inequality is load-bearing:
#     _CYCLE_CATCH_MATCH_S (0.25) < _CYCLE_REPLAN_LEAD_S (0.30).
# That is what makes the STALE-BALL case refuse rather than mis-aim. A late update
# for the ball just caught carries an arrival within the match band OF THAT CATCH,
# so it selects that mark — and the spent test then refuses it, because a mark
# within 0.25 s of now is inside the 0.30 s commit lead by construction. Raise
# this above the lead and a stale ball's update would select a catch that is still
# nominally "live", and the cup for the NEXT ball would be dragged to wherever the
# LAST one ended up. Pinned by
# `test_the_match_band_must_stay_INSIDE_the_commit_lead`.
_CYCLE_CATCH_MATCH_S = 0.25

# A3 — follower escalation backstop. Once the follower latches an escalation stop
# (sustained chase rejects: a corrupt / boundary-wedged seed), the post-publish
# retry keeps trying build_graceful_stop. After this many CONSECUTIVE failed stop
# builds while latched, the node installs a HoldPlan at the last emitted pose
# DIRECTLY (u0 step = 0, the emitter step-backstop precedent) so the corrupt-seed
# class has a terminal, loud action — never a silent keep-last forever.
_ESCALATE_HOLD_TICKS = 12

# A4 — cap on the post-publish graceful-stop retry (mode-exit / input-loss /
# escalation). The energy-informed start converges in ≤ ~3 validates; this bounds
# the worst-case block far under the ~117 ms firmware decay→sprint threshold, and
# the retry resumes next tick from the decayed seed if it doesn't converge here.
_STOP_RETRY_ITERS = 6

# I-INSTALL-1 seed-at-the-wire-horizon (emit-lead P3): seed attempts for one
# stop. A re-seed happens only when an emitter tick sampled (or the stream plan
# swapped) between the seed and the install, a window of one stop build (a few
# ms of a 25 ms tick), so two attempts are all but certain; the last installs
# unconditionally (at worst the pre-P3 lead-0 mismatch of one knot).
_WIRE_SEED_ATTEMPTS = 3

# ── Absolute knot grid (C2FF spec, 2026-09-14) ───────────────────────────────
# The emitter's deadline sequence (`_emitter_loop`) and every plan-install t0
# must agree on the SAME phase — t_k = G + k·dt — or a frame's stamped knot
# time and a fresh plan's origin land at different sub-knot offsets, which is
# exactly the off-knot sampling the C2FF probe measured as 299-679 rev/s² hand
# accel steps (see the "Unified 7-DoF cycle" C2FF comment block below). G is
# fixed at 0:
# grid nodes are exact integer multiples of `dt` in `perf_counter()` time, a
# pure function of `dt` and the current instant with no cross-thread state to
# share — the emitter loop snaps its OWN first deadline onto this grid (see
# `_emitter_loop`) instead of starting at an arbitrary phase.
def _ceil_to_grid(t: float, dt: float) -> float:
    """Smallest exact multiple of ``dt`` that is ``>= t`` (the knot grid `t_k`).

    ``- 1e-9`` guards the exact-multiple case against float noise pushing a
    value that IS already a grid node up to the NEXT one (``ceil`` of
    ``1.0000000000001`` must still read as ``1``, not ``2``).
    """
    k = math.ceil(t / dt - 1e-9)
    return k * dt


def _floor_to_grid(t: float, dt: float) -> float:
    """Largest exact multiple of ``dt`` that is ``<= t``: the newest grid
    instant that has ARRIVED at ``t`` (the catch-up overrun rule's target).

    ``+ 1e-9`` is ``_ceil_to_grid``'s guard mirrored: a value that IS a grid
    node must not read as the PREVIOUS one through float noise.
    """
    k = math.floor(t / dt + 1e-9)
    return k * dt


def _catch_up_deadline(next_deadline: float, now: float, dt: float) -> float:
    """The catch-up overrun rule (``emit_catch_up``, emitter-process.md Phase
    E0): the grid instant an OVERRUN emitter loop runs next, AT ONCE.

    Called only when ``next_deadline <= now`` (the tick that just ended ran
    past the next grid instant). Returns the NEWEST grid instant that has
    arrived, never an earlier overdue one and never one still ahead:

    * never a not-yet-due frame (BUG-110): the result is ``<= now`` (up to
      the 1e-9 knot float guard);
    * strictly after the last emitted instant and on the grid: the result is
      at least ``next_deadline`` (``last t_k + dt``), the same grid node when
      the accumulated deadline and the floor differ by float noise;
    * at most ONE overdue frame per overrun: the older overdue instants are
      dropped. Each Setpoint frame carries 3 committed Knots, so the newest
      due frame carries every Knot an older overdue one would still have
      played, and the bridge's newest-only drain would discard the older one
      anyway when both are queued.
    """
    return max(next_deadline, _floor_to_grid(now, dt))


# ── Emitter step backstop time base (2026-12-06, Event B) ───────────────────
# The `_emit_once` step backstops (Leg `max_step_rev`, Hand
# `hand_vel_limit_rps x knot_dt_s`) are per-Knot VELOCITY bounds. They compare
# this frame's u0 with the last SHIPPED frame's u0, and those two frames are
# one Knot apart only on an on-time tick: an overrun skips forward
# (`_emitter_loop`) and a backstop freeze ships nothing on its tick, so the gap
# can be 2 or more Knots. Judging a 2-Knot gap against a 1-Knot bound tripped
# falsely at a Throw release on 2026-12-06 15:53:49 (Hand 5.780 rev in 50 ms,
# 116 rev/s, against 5.000 rev) and ended the Attempt LANE_REFUSED. The bound
# is therefore scaled by the Knots elapsed between the two frames' grid knots,
# never widened in rate (the pump's 2026-09-17 rate gate is the precedent).
#
# The multiplier is capped at the Setpoint frame depth minus 1 (owner decision
# 2026-12-06; `_emit_step_cap(frame_knots)`, 2 at the shipped 3-Knot frames, 6
# at 7, never below 1; the depth is the emitter's own `frame_knots`). The
# firmware's cover is that many Knots plus a grace: a gap beyond it means the
# firmware has already run out of the last frame's Knots and stopped the lane
# itself, so the host check need not tolerate more, and uncapped a long pause
# would widen the check out of existence. ACCEPTED COST: a legitimate
# plan that moves faster than the per-Knot limits allow across a gap beyond
# the cap (for example a Throw above about 133 rev/s after two skipped ticks at
# depth 3, or a Leg above 8 rev/s) still trips falsely and freezes to a hold.
# That is accepted because the firmware has stopped the lane by then anyway, so
# the freeze costs no continuity the lane still had.


def _emit_step_cap(frame_knots: int) -> int:
    """Largest Knot multiplier of the step backstops: frame depth minus 1, at
    least 1."""
    return max(1, int(frame_knots) - 1)


def _emit_step_knots(t_k: float, last_t_k: Optional[float], dt: float,
                     max_knots: int) -> int:
    """Knots elapsed from the last shipped frame's grid knot to this one.

    Both arguments are ``_emitter_loop`` grid instants (exact multiples of
    ``dt`` up to float noise), so the ratio is an integer up to that noise and
    rounding to nearest recovers it exactly. The result is at least 1 (no prior,
    or a repeated or backward knot from a direct test caller, is judged as one
    Knot: the pre-2026-12-06 bound) and at most ``max_knots``. The step
    backstop's bound is the one-Knot bound times this count.
    """
    if last_t_k is None:
        return 1
    n = int(math.floor((float(t_k) - float(last_t_k)) / float(dt) + 0.5))
    return max(1, min(int(max_knots), n))


def _solve_cpu_suffix(reply) -> str:
    """`` (cpu X ms, ivcsw N, vcsw M)`` from a worker reply, or ``''``.

    BUG-21's starvation probe: the worker's own CPU time and context switches
    over the ``solve_s`` window. Rides inside the existing ``solve X ms`` log
    text so log greps for that phrase keep matching."""
    cpu_s = float(getattr(reply, 'cpu_s', math.nan))
    if not math.isfinite(cpu_s):
        return ''
    out = ' (cpu %.1f ms, ivcsw %d, vcsw %d)' % (
        cpu_s * 1e3, int(getattr(reply, 'ivcsw', -1)),
        int(getattr(reply, 'vcsw', -1)))
    # 2026-11-29: worker wall-clock epochs appended AFTER the existing suffix, so a
    # solve can be laid against a bridge stall's own time (matches `solve X ms (cpu...)`
    # greps unchanged). Absent (nan) for replies that carry none.
    rx = float(getattr(reply, 'rx_epoch_s', math.nan))
    b = float(getattr(reply, 'begin_epoch_s', math.nan))
    e = float(getattr(reply, 'end_epoch_s', math.nan))
    if math.isfinite(rx) and math.isfinite(b) and math.isfinite(e):
        out += ' [worker rx %.6f, begin %.6f, end %.6f]' % (rx, b, e)
    return out


def _wire_tilt(tilt_rad, is_set: bool) -> Optional[Tuple[float, float]]:
    """``InstallSegment.Request.{hold,receive,rest}_tilt_rad`` + its
    ``*_set`` flag (R4 reload, Unit U3; the flag added by the R4 phase-end
    audit, 2026-09-24; ``receive_tilt_rad`` added R5, 2026-10-02) ->
    ``segments.CatchTerminal.hold_tilt`` / ``CatchTerminal.receive_tilt`` /
    ``RestTerminal.tilt``, or ``None``.

    The FLAG says whether a tilt was given. ``(0.0, 0.0)`` is the DECAY
    REST's actual, explicit level target and must round-trip as itself, so
    zero can never mean "none" — and rosidl initialises an unset
    ``float64[2]`` to zeros, so a request built by anything other than
    ``skill_node._installer`` (a hand-issued ``ros2 service call``, a caller
    that never learned about R4) would have decoded as a level-tilt override
    and put an ordinary REST on the ``rest_slew`` path (measured refusing
    ``LIMIT_VEL`` 574.9 mm/s, handoff_U2). The flag's own rosidl default
    (false) is the "no tilt" answer regardless of the numbers; a NaN with the
    flag set is a malformed request and also decodes as ``None``.
    """
    if not bool(is_set):
        return None
    rx, ry = float(tilt_rad[0]), float(tilt_rad[1])
    if math.isnan(rx) or math.isnan(ry):
        return None
    return (rx, ry)


def _wire_banking_scale(request) -> float:
    """``InstallSegment.Request.banking_scale`` + its ``banking_scale_set``
    flag (FEAT-74 P6, 2026-12-01) -> ``segments.CatchTerminal.banking_scale``.

    The flag, not the number, says whether a scale was given: rosidl
    initialises an unset ``float64`` to 0.0, which as a scale would mean
    "Banking off", so a request built by a caller that never learned about the
    field (a hand-issued ``ros2 service call``, a stale skill_node) must decode
    as 1.0, the full Banking every catch planned with before the field
    existed. ``getattr`` keeps a request type built before the field decoding
    the same way. A set value outside ``[0, 1]`` is passed through so
    ``CatchTerminal`` refuses it by name rather than being silently clamped."""
    if not bool(getattr(request, 'banking_scale_set', False)):
        return 1.0
    return float(getattr(request, 'banking_scale', 1.0))


# C-LEVEL-2 — how far a loaded map's capture height may sit from the standard
# active plane (hw.JB_OP_DEFAULT_ACTIVE_Z_MM) before the load WARNs. Deliberately
# a few mm and not zero: the acquisition tool's `--z` is a float the operator
# types, so 170.0 vs 169.9 is a typing artefact, not a different plane, and a
# tolerance of zero would make this fire on noise and get ignored. A genuine
# off-plane capture (the --z 200 case this exists for) misses by tens of mm.
_TILT_MAP_Z_TOL_MM = 5.0

# ── Planner warm-up (one-shot, at node start) ────────────────────────────────
# See `TrajectoryNode._warm_planner_once` for WHY the throwaway solve exists.
#
# The delay is a start-up settle, not a tuned number: the executor has to be
# spinning for the timer to tick at all, and half a second puts the solve after
# the launch's own subscription/discovery churn instead of inside it. It is
# still orders of magnitude before anything can call `trajectory/plan_cycle` —
# that needs a homed robot, a TRAJECTORY mode and a seeded hold, i.e. an
# operator.
_PLANNER_WARMUP_DELAY_S = 0.5
# The synthetic window the warm-up solves: a 1.4 s SETTLE carry of a few mm at
# the cycle's own rest height. SETTLE because it is the ONE kind that needs no
# throw, no catch and no ball in the air, so it can be planned from a fabricated
# state without asserting anything false about a machine that is standing still;
# 1.4 s because that is the reference cycle period the whole Phase-3/4 ladder is
# measured at, so the warm pass walks the same knot count the live one will.
_PLANNER_WARMUP_PERIOD_S = 1.4
# The carry itself is MEASURED, not chosen: the warm-up fires ~0.5 s after
# construction, i.e. long before any session calls `trajectory/set_limits`, so it
# is gated against the CONFIG DEFAULTS (1000 / 5000 / 30000) and their jerk cap is
# what binds. Probed 2026-09-06 on this Jetson at both limit sets — default:
# 1/2/5 mm PASS, 7 mm refuses LIMIT_JERK (30833 > 30000), 10 mm refuses (44050);
# session 250/3000/150000: every one of them passes. 5 mm therefore validates
# under both with ~25 % of the default jerk budget to spare, and the wall time is
# flat across the whole sweep (175-187 ms), so a bigger carry would buy nothing.
# A refusal would still do the warming — the gate runs last — but it would print a
# WARN at every launch, which is how a real warning gets trained out of an operator.
_PLANNER_WARMUP_DX_MM = 5.0


#: Tolerance (rev) between a fresh-origin window's COMMANDED hand seed and the
#: MEASURED hand, above which the seed is RECONCILED to the measured value
#: (:meth:`TrajectoryNode._cycle_start_state`, 2026-09-16).
#:
#: THE NUMBER IS THE FIRMWARE'S OWN "same hand state" BAR.
#: ``canbridge_config.h``'s ``SCHED_RESUME_TOL_POS_HAND_REV`` = 0.05 rev is what
#: the can-bridge's ``sched_apply`` allows between a promoted frame's ``u0[6]``
#: and the hand it is already holding; a disagreement BELOW it is, by the
#: firmware's own definition, the same state and cannot produce a promotion
#: refusal or a command step the guard can see. At or above it the two channels
#: describe different machines, and the encoder is the one that is not a belief.
#: 0.05 rev is 1.63 mm of slider through ``hand_mm_per_rev`` (32.567).
#:
#: NOT ``_ARM_U0_HAND_TOL_REV`` (0.625 rev, teensy_bridge_node): that is an
#: ARMING gate — how far the first streamed knot may sit from the hand before
#: the bridge refuses to arm at all — so using it here would leave a 0.6 rev
#: disagreement unreconciled and hand the arming gate a seed it then refuses.
#: NOT ``HOMING_HAND_PARK_BAND_REV`` (0.5 rev) either: that band was the
#: retired ``REJECTED_HAND_NOT_PARKED`` refusal's bar and describes where the
#: hand is ALLOWED to be, not when two readings of it disagree.
_SEED_HAND_RECONCILE_TOL_REV = 0.05


# BUG-130 (C-LEVEL-1.A): the can-bridge's ACTIVATE_TO band, per Leg, about the
# constant Active pose (JB_OP_ACTIVATE_POSITION_REVS). The firmware is the
# enforcement point (canbridge_config.h ACTIVATE_TO_BAND_REV); teensy_link's
# rpc_args.ACTIVATE_TO_BAND_REV is the bridge's twin. This node does not import
# teensy_link (only the bridge's launch puts the repo root on PYTHONPATH), so it
# keeps its own copy, pinned equal to both by
# tests/ros/test_trajectory_node.py::test_levelled_activate_band_matches_the_firmware.
# Copied here so the refusal happens in IDLE, before anything moves, naming the Leg.
ACTIVATE_TO_BAND_REV = 0.10


def levelled_activate_band_refusal(targets) -> str | None:
    """None if all six Leg targets are finite and inside ``ACTIVATE_TO_BAND_REV``
    of the constant Active pose, else the refusal naming each offending Leg and
    its distance (rev and mm). Never clips."""
    consts = [float(c) for c in hw.JB_OP_ACTIVATE_POSITION_REVS]
    if len(targets) != len(consts):
        return f'{len(targets)} Leg targets, expected {len(consts)}'
    bad = []
    for i, (t, c) in enumerate(zip(targets, consts)):
        d = float(t) - c
        if not math.isfinite(d) or abs(d) > ACTIVATE_TO_BAND_REV:
            mm = d / float(hw.GEOM_MM_TO_REV[i]) if math.isfinite(d) else d
            bad.append(f'Leg {i} {d:+.4f} rev ({mm:+.2f} mm)')
    if not bad:
        return None
    return ('the Levelled Active pose is outside the can-bridge ACTIVATE_TO band '
            f'({ACTIVATE_TO_BAND_REV} rev of the constant Active pose): '
            + ', '.join(bad)
            + ' -- the correction is too large at the neutral (about 2 deg), so '
              'the Level is likely wrong; re-run level')


class TrajectoryNode(Node):
    """Thin ROS wrapper; the trajectory math lives in ``jugglebot.motion.trajectory``.

    Args:
        geom: injected :class:`StewartGeometry` (tests); built from config if None.
        command_pub_factory: zero-arg callable returning a PUB with ``send(dict)`` /
            ``close()`` (tests inject a capturing fake); ``SetpointCommandPub`` if None.
        start_emitter: start the 40 Hz emitter thread in ``__init__`` (production).
            Tests pass ``False`` and drive ``_emit_once`` / the seeding + services
            directly.
    """

    def __init__(self, *, geom: StewartGeometry | None = None,
                 command_pub_factory=None, start_emitter: bool = True,
                 segment_solver=None):
        super().__init__('trajectory_node')
        # BUG-58 cpu_partition (opt-in, default OFF): pin THIS process to the
        # stream cores FIRST, before any thread exists, so the emitter and every
        # later thread inherit it.  The solver worker gets solver_cpus below.
        self.declare_parameter('cpu_partition', False)
        self.declare_parameter('stream_cpus', list(_tuning.DEFAULT_STREAM_CPUS))
        self.declare_parameter('solver_cpus', list(_tuning.DEFAULT_SOLVER_CPUS))
        self._cpu_partition = bool(self.get_parameter('cpu_partition').value)
        self._solver_cpus = None
        if self._cpu_partition:
            ok, txt = _tuning.pin_process(
                self.get_parameter('stream_cpus').value)
            try:
                self._solver_cpus = _tuning.parse_cpus(
                    self.get_parameter('solver_cpus').value)
            except Exception as e:          # noqa: BLE001 -- fail-open
                ok, txt = False, '%s (solver_cpus: %s)' % (txt, e)
            if ok:
                self.get_logger().info(
                    'BUG-58 cpu_partition ON: trajectory_node pinned to cpus '
                    '%s, solver worker to cpus %s'
                    % (txt, _tuning.format_cpus(self._solver_cpus)))
            else:
                self._solver_cpus = None
                self.get_logger().warning(
                    'BUG-58 cpu_partition requested but NOT applied '
                    '(fail-open, scheduling unchanged): %s' % txt)
        # Record everything, show little (operator console phase 2; see
        # skill_node's __init__): per-install detail -- accepted/refused
        # install_segment, the cycle seed, the 30 s clock-offset refresh --
        # is logged at DEBUG, and this logger records DEBUG so launch.log, the
        # per-process file and /rosout keep it while the launch console keeps
        # it off the screen. Foxy has no per-logger --log-level, hence here.
        self.get_logger().set_level(LoggingSeverity.DEBUG)

        self._geom = geom if geom is not None else StewartGeometry()
        self._mm_to_rev = np.asarray(self._geom.mm_to_rev, dtype=float)
        self._limits = TrajectoryLimits.from_config(hw)
        self._emitter = KnotEmitter(self._geom, knot_dt_s=hw.JB_TRAJ_KNOT_DT_S)
        self._neutral_pose = np.array(
            [0.0, 0.0, float(hw.JB_OP_DEFAULT_ACTIVE_Z_MM), 0.0, 0.0, 0.0])
        self._pub_factory = command_pub_factory

        # ── Lean shaping (Phase 4; config default 0.6 since 2026-07-17) ──
        # The lever arm + gravity are fixed; the gain is per-move (config default,
        # overridable per go_to_pose call for the hardware A/B). _make_shaper builds
        # a LeanShaper for a given effective gain.
        self._config_lean_gain = float(hw.JB_TRAJ_LEAN_GAIN)
        self._gravity_mm_s2 = float(hw.GRAVITY_MMPS2)
        # Shaped-move duration search (shaped-planning-efficiency Phase 2): the
        # retiming model proposes T and the unchanged gate verifies it; a rejection
        # falls back to the legacy stretch+bisection loop inside build_move. Config-
        # gated so a hardware A/B can force the legacy loop without a redeploy.
        self._retime_model = bool(hw.JB_TRAJ_RETIME_MODEL)

        # ── Timed targets + catch (Phase 5) ──────────────────────
        # ROS-clock → perf_counter offset plumbing (plan Architecture's single
        # conversion point). perf_counter is CLOCK_MONOTONIC on Linux (system-wide,
        # comparable across processes and with catch_coordinator_node's perf-domain
        # arrival_time), so the emitter thread and the catch path share one time
        # base. Since the lead_time_s interface change the timed_target SERVICE
        # carries a RELATIVE lead (anchored at handler entry on perf_counter), so
        # this offset currently has NO consumer — retained (mirrors
        # catch_coordinator_node) for any future ROS-clock-timed surface.
        self._ros_to_perf_offset = self._measure_clock_offset()
        self._clock_offset_history = [self._ros_to_perf_offset]
        # catch/dynamic_target pose is STOW-relative — the SAME frame as the trajectory
        # pose convention (0 = the stow plane at GEOM_INITIAL_HEIGHT, ~170 = active):
        # the coordinator subtracts GEOM_INITIAL_HEIGHT from the world-frame intercept,
        # and the wire historically forwarded VERBATIM into the (stow-relative) wire
        # frame. Hardware-verified 2026-07-23: this node's previous "+ active_z lift"
        # (which assumed an active-relative wire per a false premise about the wire
        # convention) double-counted the active height, commanding z ≈ 341 mm and
        # driving every catch reach out of stroke (leg hard max 275 mm) — the Phase-7
        # pre-registered open question, answered. No z conversion happens here anymore.
        self._catch_reach_freeze_s = float(hw.JB_TRAJ_CATCH_REACH_FREEZE_S)
        # Quiescent hold after the catch seat: once arrival + this window has fully
        # passed, the freeze is released so a later catch/dynamic_target supersedes as a
        # new reach (repeated catches — Phases 8/9), rather than being silently dropped
        # forever behind a latched freeze.
        self._catch_settle_hold_s = float(hw.JB_TRAJ_CATCH_SETTLE_HOLD_S)
        # Absolute (perf) arrival time of the committed catch reach, or None. Once
        # within catch_reach_freeze_s of it, later target jitter is ignored (the reach
        # is frozen into the catch). Reset on the catch-armed latch edges / a fresh seed.
        self._catch_arrival_perf = None
        # Catch-armed latch (reload-action-catch-latch plan). While True,
        # ``catch/dynamic_target`` installs a ``build_catch`` reach — the latch is the
        # catch TRIGGER the RELOAD action raises for the flight window (it is the sole
        # catch trigger). The node stays in TRAJECTORY (already streaming +
        # motion-capable), so the latch is NOT a member of any mode set; the
        # freeze-reset + graceful-stop bookkeeping is keyed off the latch EDGES (see
        # _svc_arm_catch). Read only on the executor thread (_on_dynamic_target), so a
        # plain bool needs no lock.
        self._catch_armed = False
        # Reach-envelope enforcement (build_catch documents the ≤ envelope excursion as
        # the CALLER's responsibility — this is the enforcement point). Any catch
        # target farther than the envelope (3D) from the CENTER is rejected WORKSPACE
        # before planning. Bounds two observed failure classes (2026-07-23): a
        # frame-convention regression on the wire (rejected loudly at ~170 mm instead
        # of as a cryptic leg-stroke graze) and the platform chasing a drifting
        # ball-tracker landing estimate hundreds of mm sideways during the flight
        # window. None while disarmed.
        #
        # THE CENTER IS THE NOMINATED CATCH POINT — contract C-REACH-1
        # (ros_ws/docs/catch_reach_envelope.md), 2026-07-29. It is taken from the
        # arming coordinator's catch/reach_center declaration when one is pending at
        # the RAISE edge, and otherwise from the commanded position at that edge (the
        # co-located default, byte-identical to the pre-C-REACH-1 behaviour and
        # correct for the reload path, whose catch IS the held pose).
        #
        # Why the change: the envelope exists to bound how far an UNREQUESTED,
        # drifting landing estimate can drag the platform. Centring it on the held
        # pose silently also capped REQUESTED displacement — so a deliberate,
        # coordinator-computed A→B toss reach past 80 mm was rejected WORKSPACE
        # mid-flight with the ball already airborne (hardware, 4/4: bag
        # 2026-07-27_16-07-30, 113-141 mm goals). Centring on B keeps the drift bound
        # exactly as tight (±envelope around where the catch is supposed to happen)
        # while letting requested reach be gated by its own pre-throw contract.
        self._catch_reach_envelope_mm = float(hw.JB_TRAJ_CATCH_REACH_ENVELOPE_MM)
        self._catch_envelope_center = None
        # Pending catch/reach_center declaration (STOW xyz), or None. Written by the
        # topic callback, CONSUMED-AND-CLEARED by the next trajectory/arm_catch call
        # of any kind — see _svc_arm_catch for why "any kind" is the safe rule.
        self._pending_reach_center = None

        # ── Parameters ─────────────────────────────────────────
        self.declare_parameter('control_mode_topic', 'control_mode_topic')
        self.declare_parameter('go_home_duration_s', 2.0)
        self.declare_parameter('robot_state_stale_s', 0.5)
        # Follower input-loss timeout: if no fresh platform_pose target arrives
        # within this window (the SpaceMouse node itself publishes an ACTIVE-pose
        # hold on unplug, so this is the backstop for that node dying entirely), the
        # emitter installs a graceful stop. Kept well under the 250 ms staleness
        # E-STOP — the emitter keeps streaming hold frames throughout, so input loss
        # never approaches a wire-staleness fault.
        self.declare_parameter('follower_input_loss_s', 0.4)
        self._go_home_duration_s = float(
            self.get_parameter('go_home_duration_s').value)
        self._robot_state_stale_s = float(
            self.get_parameter('robot_state_stale_s').value)
        self._follower_input_loss_s = float(
            self.get_parameter('follower_input_loss_s').value)
        self._stream_modes = frozenset(_DEFAULT_STREAM_MODES)

        # ── SpaceMouse/GUI follower (Phase 3) ───────────────────
        self._follower = TargetFollower(
            self._geom, horizon_s=float(hw.JB_TRAJ_SPACEMOUSE_HORIZON_S))
        # Latest streaming target as an atomic (pose_6dof, perf_counter) tuple —
        # written by the platform_pose callback (executor thread), drained by the
        # emitter thread (drain-to-latest: only the newest tuple is ever read).
        self._follower_target = None
        self._follower_input_lost = False
        # perf_counter at follower-mode entry — a None target within the input-loss
        # window SINCE ENTRY is the pre-first-frame grace period, NOT input loss.
        self._follower_entry_mono = None
        # A graceful stop is wanted but build_graceful_stop currently rejects the
        # seed (near-boundary outward-moving: decel overshoot > boundary margin).
        # _emit_once retries it every tick from the decaying live state until it
        # converges — instead of latching failure. Set by mode-exit AND input-loss.
        self._pending_stop = False
        # A3 escalation latch: set when the follower reports escalate=True (sustained
        # chase rejects → a corrupt / boundary-wedged seed). While set, target
        # freshness does NOT clear _pending_stop (so the stop machinery keeps running
        # through a live 40 Hz stream); cleared ONLY by a follower plan accepted +
        # installed, a reseed, or leaving the follower mode. _escalate_stop_fail_count
        # counts consecutive failed stop builds while latched → the HoldPlan backstop.
        self._escalation_stop = False
        self._escalate_stop_fail_count = 0
        # Gravity-levelling correction (identity = none). Composed into the
        # rotation of every EXTERNAL pose at ingest and into no derived pose —
        # contract C-LEVEL-1, ros_ws/docs/levelling_frame.md. The transform itself
        # lives in motion/levelling.py (one implementation, two consumers); this
        # is only the stored value, rewritten by _on_gravity_offset.
        self._gravity_correction = levelling.identity_correction()
        # C-LEVEL-1's OBSERVABILITY half: has this process ever been told what
        # level is? The stored R above cannot answer that — a genuinely level
        # machine publishes a zero offset, whose correction IS identity, so
        # "R == I" conflates "no correction loaded" with "correction loaded and
        # it is zero". Only the second is safe to throw from. Published on
        # trajectory/status so the toss's REJECTED_NOT_LEVELLED gate observes the
        # node that APPLIES the correction rather than a proxy for it: the
        # Teensy-persisted RobotState.levelling_complete stays True across a
        # relaunch that empties this field, and gating on it would pass in
        # exactly the state the gate exists to refuse.
        # Written on the executor thread (_on_gravity_offset), read on the 5 Hz
        # status timer — a plain bool is GIL-atomic across that split (the
        # _guard_frozen pattern above).
        self._gravity_correction_loaded = False
        # The EFFECTIVE offset behind that matrix, [tilt_x, tilt_y] rad — the
        # wire reading from /gravity_offset PLUS level_trim_deg (below), in
        # that same convention (motion/levelling.offset_with_trim). C-LEVEL-2
        # composes `level_offset + map residual` in ROTATION-VECTOR space and
        # passes the sum through ONE Rodrigues, so the ingest sites need the
        # offset itself, not the pre-built matrix. Both are stored: the
        # matrix above stays the C-LEVEL-1 answer and is what the map-degrade
        # path falls back to, so no ingest ever has to rebuild it under a fault.
        # Written and read on the executor thread only, always as a pair with
        # the matrix above (see _on_gravity_offset / _apply_level_trim_param).
        self._gravity_offset = (0.0, 0.0)
        # The RAW wire reading behind the EFFECTIVE offset above, stored
        # separately so a runtime `level_trim_deg` change
        # (_on_set_parameters) can re-derive the effective offset without
        # waiting for the orchestrator to re-publish /gravity_offset (it is
        # a latched, one-shot-per-boot publish — see _on_gravity_offset).
        self._gravity_offset_raw = (0.0, 0.0)
        # A3 (2026-10-04): a small, bounded OPERATOR trim [trim_x, trim_y]
        # deg, ADDED to the raw offset above at the same point and in the
        # same convention as /gravity_offset itself — BEFORE the sign flip in
        # levelling.correction_from_offset. It exists to correct a static
        # residual lean the `level` procedure's inclinometer reading does not
        # capture (measured from ball free-flight fits against the
        # commanded/mocap platform attitude — see
        # tools/probes/level_vs_ballfit.py); it is not a replacement for
        # `level`. All arithmetic/validation is
        # motion/levelling.validate_trim_deg / offset_with_trim — this node
        # only stores state and logs. Declared as a parameter immediately
        # below so `_apply_level_trim_param` can seed _gravity_offset from it
        # (default [0, 0] is a no-op: bit-identical to no trim at all).
        self._level_trim_deg = (0.0, 0.0)
        self._level_trim_logged = False
        self.declare_parameter('level_trim_deg', [0.0, 0.0])
        self._apply_level_trim_param(self.get_parameter('level_trim_deg').value)

        # ── C-LEVEL-2: the pose-dependent residual tilt map ──────
        # `None` = no calibration loaded ⇒ behaviour is EXACTLY C-LEVEL-1. The
        # map is a refinement and never a gate: an absent file is silent, an
        # invalid one is loud, and neither blocks a session (the toss's
        # REJECTED_NOT_LEVELLED still keys on _gravity_correction_loaded alone).
        # Single-reference swap discipline, exactly as _on_gravity_offset does
        # for the correction: a load or a trajectory/reload_tilt_map rebinds
        # this name in one assignment, so an ingest in flight either sees the
        # whole old map or the whole new one. TiltMap freezes its own arrays
        # read-only, so a shared reference cannot be mutated underneath a reader.
        self._tilt_map = None
        self._tilt_map_loaded = False
        self._tilt_map_version = ''
        self._tilt_map_path = ''
        # WARN-once latch for the ingest degrade path (a non-finite intent pose
        # makes the lookup raise). Reset on every load/reload so a fresh map gets
        # a fresh warning; without it a NaN-emitting client would log at the full
        # ingest rate. See _tilt_map_degraded.
        self._tilt_map_degrade_logged = False
        # WARN-once latch for the DORMANT state: a map is loaded but no
        # `/gravity_offset` has arrived, so _active_tilt_map suppresses it. Same
        # reset discipline and the same reason (per-pose logging at ingest rate
        # would bury everything else). See _active_tilt_map.
        self._tilt_map_dormant_logged = False
        self._load_tilt_map()

        # ── Plan + streaming state (written on ROS + emitter threads) ──
        self._plan_lock = threading.Lock()
        self._active_plan = None          # current TrajectoryPlan (None until seeded)
        self._plan_t0 = None              # perf_counter at install (plan-time origin)
        # I-INSTALL-1 seed-at-the-wire-horizon (emit-lead P3, 2026-11-25): the
        # grid tick ``t_k`` of the last emitter tick that took its stream
        # snapshot, written by `_emit_once` under `_plan_lock` on EVERY tick
        # (streaming or not). A stop seeded at the wire horizon reads it to
        # find the first tick that has not sampled yet; None = no tick has
        # sampled, so nothing is on the wire and a stop is seeded at now.
        self._emit_claimed_t_k = None
        # I-INSTALL-1 (2026-10-16): the STREAMING view of a future-origin
        # install -- a StreamHandoff(source = what the wire was playing,
        # head = `_active_plan`) while the head's origin is still ahead, else
        # None. `_active_plan` stays the PLANNING head (every splice, re-aim,
        # status and refusal reader); the wire reads `_stream_plan_locked()`.
        # Written only by `_install` (and lazily cleared by the emitter once
        # the origin has passed); bound to its head by identity, so any
        # direct `_active_plan` assignment (the emitter's backstop freeze, the
        # escalation hold) drops it without a write here.
        self._handoff = None
        self._seeded = False              # a real telemetry seed has been installed
        self._streaming = False           # current mode is a streaming mode
        # FIX 1 — Teensy guard-latch freeze. Set True on the RISING edge of a latched
        # guard fault (read off the bridge's /link_status) WHILE streaming: the
        # emitter keeps publishing (so the stream never trips SETPOINT_STALE) but no
        # planning advances u0 — hold-at-measured persists — until CLEAR_ERRORS
        # releases the guard. Written on the executor thread (_on_link_status /
        # _on_control_mode), read on the emitter thread (_post_publish_planning); a
        # plain bool is GIL-atomic across the one-writer/one-reader split.
        self._guard_frozen = False
        # Streamed-lane latch (Unit C2). The firmware group holds a LATCHED lane
        # (/link_status sched_hold_latched=1) and/or the bridge is running its
        # automatic /recover_lane (lane_recovery=in_progress). Both refuse every
        # advancing command (a plan that keeps walking walks the guard residual while
        # the legs never move) but NEVER freeze the installed descent, and
        # reseed_from_measured stays open (it is the recovery's own step 1).
        self._lane_latched = False
        self._lane_recovery = 'idle'
        self._lane_recovery_stage = ''
        self._current_mode = ''
        # ── Arming contract (A5, see ARMING_CONTRACT.md) ──────────
        # The wire's arming state, mirrored from /link_status 'mpc_active'.
        # This node has no authority over arming — it only makes the disarmed
        # wire LOUD: an accepted motion command while disarmed executes into a
        # dropped stream (the 2026-07-15 silent no-op battery: two moves
        # "accepted", realized peaks on /trajectory/diagnostics, zero motion,
        # setpoints_sent frozen at 0). Plain bool across threads (GIL-atomic).
        self._wire_armed = False
        # is_homed from robot_state — gates SEEDING (A5): mid-homing the legs sit
        # at arbitrary index-search positions below the workspace hard margin, so
        # every seed attempt failed the gate at the 100 Hz telemetry rate (4091
        # ERROR lines in 41 s on 2026-07-15, burying the real fault). Before
        # homing completes there is nothing valid to hold anyway.
        self._is_homed = False
        self._seq = 0
        self._last_motor_rev = None       # prior emitted u0 (step-bound defence)
        self._last_hand_rev = None        # prior emitted hand_rev (7th-channel step defence)
        # Grid knot t_k of the last SHIPPED frame, the time base of both step
        # backstops (`_emit_step_knots`). Written with the two priors above on
        # every send and read only while a prior is set, so it needs no reset.
        self._last_ship_t_k = None
        self._last_pose = self._neutral_pose.copy()
        # Latest emitted frame's gravity-FF torque vector (TRUE Nm, extension-
        # positive) — stashed by the 40 Hz emitter, republished at 5 Hz on
        # leg_torques_diagnostic by _publish_status. None until the first frame
        # ships (so nothing publishes before frame 1). One writer (the emitter
        # thread), one reader (_publish_status): a plain reference assignment is
        # GIL-atomic — no lock, no copy (the reader treats it as immutable).
        self._last_torque_Nm = None
        self._last_rejection = ''
        # WHICH term `_install_continuity_ok` refused on, with its numbers. Set on
        # every call to that guard; read by the refusal messages so an operator
        # reading one knows whether it was a position or a VELOCITY discontinuity.
        self._continuity_detail = ''
        # Latest robot_state seed source (pos_estimate rev, Jugglebot ext convention).
        self._latest_pos_rev = None
        self._robot_state_mono = 0.0
        # ── The hand's MEASURED state, axis 6 of the same robot_state ──
        # The leg path never reads these. They exist for ONE consumer: the unified
        # cycle's start state, which needs where the slider physically IS when no
        # hand track is streaming (a legacy plan carries none, so `_last_hand_rev`
        # is None and there is nothing commanded to seed from). None until a
        # seven-axis robot_state arrives — an older/shorter message leaves them
        # None rather than fabricating a zero, because a fabricated 0.0 rev is the
        # BOTTOM of the stroke and would plan a launch from a place the hand is not.
        self._latest_hand_rev = None
        self._latest_hand_vel_rps = None
        # Emitter jitter diagnostic (max inter-tick gap over the last window).
        self._max_emit_gap_s = 0.0
        self._last_emit_mono = None
        # Post-publish follow-block cost diagnostic (C3): max duration of the
        # pending-stop retry + follower replan block over the last window. Exposed
        # alongside _max_emit_gap_s so /diagnose can confirm the block stays far
        # under the ~117 ms decay→sprint threshold. `_last_alpha` is the follower's
        # last chase progress fraction (1.0 = reached, <1 = capped, 0 = stop).
        self._max_follow_block_s = 0.0
        self._last_alpha = 1.0
        # Measured leg peaks of the last accepted move (for trajectory/diagnostics).
        # `_last_peak_*` are the gate's PREDICTED peaks (fine-sampled, from the report
        # at plan time). `_run_peak_*` are the REALIZED peaks tracked from the actual
        # emitted knots as the active plan executes (Phase 4 ramp observability),
        # reset per install. `_lean_gain_active` is the gain baked into the active
        # plan (0.0 for a hold / lean-off move) — published so /diagnose can label
        # the A/B arm each move belongs to.
        #
        # READ BEFORE TRUSTING `_last_peak_*` IN AN INVESTIGATION. It is written
        # ONLY by the install paths that have a FeasibilityReport in hand:
        # `_svc_go_to_pose`, `_plan_and_install_timed`, `_plan_and_install_catch`
        # and the follower replan (that one only when its result CARRIES a
        # report). Every one of those writes AFTER its `_install` call, because
        # `_install` CLEARS these to 0.0 — so the six install paths with no report
        # (`_svc_hold`, `_svc_go_home`, `_install_guard_descent`,
        # `_retry_pending_stop`, `_install_graceful_stop` and the follower's
        # input-loss stop) publish 0.0 rather than the SUPERSEDED plan's peaks under
        # an already-advanced `move_seq`. `peak_leg_* == 0.0` therefore reads "this
        # install carried no prediction", never "the previous plan's numbers".
        # NOT the same thing as "cached": the 2026-07-25 investigation read
        # `14.2 / 142.4 / 3950` identically before and after a catch install and
        # inferred staleness, but a catch plan's predicted peaks are the
        # fixed-shape 0.15 s tilt-through-seat decay's peaks WHENEVER the reach
        # is small enough for that decay to dominate — so a NEAR-DEGENERATE
        # catch repeats them at any lead. The converse does NOT hold and must
        # not be read into this: a large reach exceeds the decay floor and its
        # predicted vel scales as displacement/lead. Same bag, the two reload
        # catch installs published `23.6` and `23.8` mm/s against the toss
        # catches' `14.2`. Predicted peaks MOVING between two catch installs is
        # therefore normal and is NOT evidence that a non-catch plan came in
        # between. Settled from raw bag data by
        # `tools/probes/catch_reach_replay.py`.
        self._last_peak_vel_mmps = 0.0
        self._last_peak_acc_mmps2 = 0.0
        self._last_peak_jerk_mmps3 = 0.0
        self._run_peak_vel_mmps = 0.0
        self._run_peak_acc_mmps2 = 0.0
        self._run_peak_jerk_mmps3 = 0.0
        self._prev_frame_leg_acc = None    # for the realized-jerk tick difference
        self._lean_gain_active = 0.0
        # Monotonic per-move install counter, published on trajectory/diagnostics so
        # /diagnose can segment consecutive go_to_pose moves. `plan.kind` stays 'move'
        # for a completed move's whole terminal-hold lifetime, so back-to-back moves
        # (the ramp battery inserts NO hold between them) carry an unbroken
        # plan_kind='move' run — move_seq is the only unambiguous per-move boundary.
        # Bumped ONLY on a discrete accepted go_to_pose (NOT per follower replan), so
        # a spacemouse stream stays one window rather than thousands.
        self._move_seq = 0

        # ── The ACTIVE unified cycle (plan Phase 4) ──────────────
        # `(CyclePlan, CycleMeta, t0_mono)` for the cycle currently installed, or
        # None. It is a RECORD of what was installed, not a second source of truth
        # about what is streaming: `_active_plan` / `_plan_t0` stay the authority
        # (the emitter reads only those), and this is cleared the moment any
        # non-cycle install supersedes it — otherwise an EXTEND would chain onto a
        # plan the emitter stopped playing minutes ago.
        #
        # Written on the executor thread (the service handlers) and read there;
        # `_publish_status` reads it on the 5 Hz timer, which is the SAME thread
        # (single-threaded executor, no callback groups — see `main`). No lock is
        # needed and none is taken; adding a callback group later would change that.
        self._cycle = None
        # Which install path owns the ACTIVE CyclePlan: `_OWNER_CYCLE` for
        # `trajectory/plan_cycle` (the superseded FSM path, whose catches the
        # legacy coordinator is entitled to re-aim) or `_OWNER_SEGMENT` for
        # `trajectory/install_segment` (the skill stack, which aims its own
        # catches and must not be re-aimed from under itself — see
        # `_on_dynamic_target`). None whenever there is no active cycle.
        self._cycle_owner = None
        # Catch-side replans spent on the CURRENT INSTALLED WINDOW. Reset by a
        # NEW install and by an EXTEND — i.e. by the two operations that give the
        # cycle a fresh terminal release to re-aim toward — and by nothing else.
        #
        # It used to be reset on a TIME comparison against the release instant as
        # well, and that made the bound unenforceable: a landing update is a
        # revision of where the ball in the AIR will come down, so every one of
        # them arrives AFTER the release it belongs to, and the epoch compare
        # therefore handed the budget back on every single call. Counting against
        # the install is also what the operator can reason about — "two re-aims
        # per plan I asked for" — rather than against a clock they cannot see.
        self._cycle_replans = 0
        # Measured wall time of the last plan_cycle callback (ms) — the split
        # budget's (core <= 50 ms, total <= 250 ms) observable.
        self._cycle_plan_wall_ms = 0.0

        # ── trajectory/install_segment (skill-stack R2, Unit D2) ─────────
        # SegmentConfig and the splice lead are node attributes built ONCE from
        # the skills defaults, mirroring `_limits`/`_geom` — a fresh copy per
        # call would be a second source for the same constant.
        # ONE knob is a parameter: the pre-release platform hold (R4, 2026-09-29;
        # unified_cycle.PRE_RELEASE_HOLD_S), so a sitting can A/B it (default 0 since 2026-10-31) with
        # `pre_release_hold_s:=0.1` (on).
        # float() because a launch override of `0` arrives as an int.
        self.declare_parameter('pre_release_hold_s',
                               float(sk_seg.SegmentConfig().pre_release_hold_s))
        _pre_hold_s = float(self.get_parameter('pre_release_hold_s').value)
        if not 0.0 <= _pre_hold_s <= 0.25:
            raise ValueError(
                'pre_release_hold_s must be in [0, 0.25] s, got %r' % _pre_hold_s)
        # `planner_mode` ('level' | 'pose', two-ball-oval P3) is ONLY the
        # DEFAULT for an InstallSegment request that carries none (''): the
        # LIVE switch is skill_node's `planner_mode` parameter, which rides on
        # every request (it drives the nomination / online check AND the plan, so the
        # two cannot disagree). Deliberately NOT live-settable here -- a second
        # live knob would be an unenforced twin of that one.
        self.declare_parameter('planner_mode',
                               str(sk_seg.SegmentConfig().planner_mode))
        _planner_mode = str(self.get_parameter('planner_mode').value)
        if _planner_mode not in uc.PLANNER_MODES:
            raise ValueError('planner_mode must be one of %r, got %r'
                             % (uc.PLANNER_MODES, _planner_mode))
        # The Hand's release shape (C-HAND-5), a parameter so a Sitting can
        # A/B it (2026-12-04): true = the stepped release (default, production
        # since 2026-11-02), false = the continuous release flown through
        # 2026-11-01. Live-settable between goals only, like the hold above.
        self.declare_parameter('release_acc_step', bool(uc.RELEASE_ACC_STEP))
        _release_acc_step = self._release_acc_step_value(
            self.get_parameter('release_acc_step').value)
        if _release_acc_step is None:
            raise ValueError('release_acc_step must be a bool, got %r'
                             % (self.get_parameter('release_acc_step').value,))
        self._segment_cfg = sk_seg.SegmentConfig(
            pre_release_hold_s=_pre_hold_s, planner_mode=_planner_mode,
            release_acc_step=_release_acc_step)
        self.get_logger().info(
            'wire budget: emit_lead_knots=%d WIRE_READ_KNOTS=%d LEAD_KNOTS=%d '
            'HANDOFF_LEAD_KNOTS=%d FRESH_THROW_LEAD_KNOTS=%d '
            'CATCH_FREEZE_S=%.3f BUMP_FREEZE_LEAD_S=%.3f '
            'FRESH_REST_REBASE_S=%.3f'
            % (sk_exec.EMIT_LEAD_KNOTS, sk_exec.WIRE_READ_KNOTS, sk_exec.LEAD_KNOTS,
               sk_exec.HANDOFF_LEAD_KNOTS, sk_exec.FRESH_THROW_LEAD_KNOTS,
               sk_exec.CATCH_FREEZE_S, sk_bump.BUMP_FREEZE_LEAD_S,
               sk_exec.FRESH_REST_REBASE_S))
        self.get_logger().info(
            'segment config: pre_release_hold_s=%.3f s, post_release_hold_s='
            '%.3f s, planner_mode default=%s, release_acc_step=%s'
            % (self._segment_cfg.pre_release_hold_s,
               self._segment_cfg.post_release_hold_s,
               self._segment_cfg.planner_mode,
               self._segment_cfg.release_acc_step))
        # Live, so a sitting A/Bs the hold between attempts without a relaunch
        # (`ros2 param set /trajectory_node pre_release_hold_s 0.0`). Safe
        # mid-chain: the swap only reaches the NEXT install_segment, and each
        # release records the hold it was planned with (ReleaseMark), which is
        # what the splice guard reads -- never this config.
        self.add_on_set_parameters_callback(self._on_set_parameters)
        # The GENERAL lead -- the warm-up REST's only. `_svc_install_segment`
        # derives each install's lead per kind (`schedule.install_lead_s`).
        self._segment_lead_s = sk_exec.LEAD_S
        # The previous accepted Segment's QP working set — CARRIED, not cached
        # (owner decision, brief_D2_ros_shell.md § B): one attribute, overwritten
        # on every accepted install_segment, cleared on any non-cycle install
        # (see `_install`) because a warm start seeded from a plan no longer on
        # the wire describes a solve that never happened.
        self._segment_warm_start = None

        self._pub = None
        self._emit_stop = threading.Event()
        self._emit_thread = None
        # BUG-96: set by the emitter thread when it could not bind :5557. main()
        # reads it right after construction (early exit) and again after the
        # executor returns, and exits non-zero.
        self.emitter_bind_failed = False
        # BUG-96: set by the emitter thread once the bind has resolved either
        # way (success or failure), so main() can wait for the verdict instead
        # of racing it.
        self._emit_bind_done = threading.Event()

        # ── Subscriptions ───────────────────────────────────────
        mode_topic = str(self.get_parameter('control_mode_topic').value)
        self.create_subscription(String, mode_topic, self._on_control_mode, 10)
        self.create_subscription(RobotState, 'robot_state',
                                 self._on_robot_state, 10)
        # SpaceMouse / GUI streaming target (Phase 3).
        self.create_subscription(PlatformPoseCommand, 'platform_pose_topic',
                                 self._on_platform_pose, 10)
        # Gravity-levelling correction (verbatim port from mpc_bridge_node).
        self.create_subscription(Float64MultiArray, 'gravity_offset',
                                 self._on_gravity_offset, 10)
        # FIX 1 — Teensy guard state. The bridge publishes /link_status (a
        # DiagnosticStatus) at 10 Hz carrying the guard 'fault_state' KeyValue; we
        # watch it so a latched E-STOP freezes command advancement instead of letting
        # u0 run away (the 2026-07-10 stuttering-stroke runaway).
        self.create_subscription(DiagnosticStatus, 'link_status',
                                 self._on_link_status, 10)

        # ── Services ────────────────────────────────────────────
        self._hold_cbg = ReentrantCallbackGroup()
        # Monotonic counter of installs that CANCEL what a concurrent solve was
        # planning. Only `_svc_hold` bumps it, because it is the only callback
        # that can execute while a solve is in flight (it is the only reentrant
        # one); see `_install`'s `require_epoch` and `bump_epoch`.
        #
        # SCOPE — every service whose handler PLANS and then installs carries the
        # guard, not just install_segment: `go_home`, `go_to_pose` and
        # `timed_target` were all serialized behind the hold before the
        # reentrant group existed, and each now takes hundreds of ms during which
        # a hold can land. A move installed over a hold undoes the operator's
        # cancel exactly as a segment would. Each captures the epoch at handler
        # entry and refuses through its own existing failure path.
        self._install_epoch = 0
        # ── `trajectory/hold` runs on its OWN reentrant group ────────────────
        # WHY, and it is a safety property rather than a throughput one. Every
        # other callback here shares the default MUTUALLY-EXCLUSIVE group, so a
        # `plan_cycle` solve (387 ms idle, 1.06 s loaded) blocks the executor for
        # its whole duration. The coordinator's last resort when a STEADY extend
        # is running out of time is to give up at `supersede_deadline - 0.160 s`
        # and HOLD — but that hold queued BEHIND the very solve it was cancelling,
        # so it could not execute until the solve returned and it landed after the
        # cliff: the emitter had already sampled `tau = duration - dt` and shipped
        # the release segment with `v1 = 0` against a true 93 rev/s, inside every
        # firmware guard (see `unified_cycle.latest_supersede_time_s`). The
        # client-side alternative — give up a whole solve earlier — raises the
        # practical dwell floor to ~1.15 s and still cannot guarantee it under
        # load, so the fix is here.
        #
        # ONLY the hold moves. Everything else keeps today's serialisation, so
        # `plan_cycle` still cannot interleave with the timers and subscriptions it
        # shares state with. What the hold touches concurrently is covered:
        # `_current_state()` and `_install()` both take `_plan_lock`; `_seeded`,
        # `_current_mode`, `_limits` and `_last_rejection` are single attribute
        # reads/writes of an immutable value (CPython-atomic), and a mode change
        # racing a hold is inherently racy at the wire in any case.
        self.create_service(Trigger, 'trajectory/hold', self._svc_hold,
                            callback_group=self._hold_cbg)
        self.create_service(Trigger, 'trajectory/go_home', self._svc_go_home)
        self.create_service(GoToPose, 'trajectory/go_to_pose',
                            self._svc_go_to_pose)
        self.create_service(SetTrajectoryLimits, 'trajectory/set_limits',
                            self._svc_set_limits)
        self.create_service(TimedTarget, 'trajectory/timed_target',
                            self._svc_timed_target)
        # ONE skill segment, installed at a fresh origin or spliced into the
        # streaming plan (skill-stack R2, Unit D2 — InstallSegment.srv). The
        # SOLVE runs inside this callback — ~250 ms budgeted — because only this
        # node holds the live commanded state the window must start from; the
        # emitter is a separate thread and never stalls, but the executor does,
        # exactly as go_to_pose already does. `trajectory/plan_cycle` (the FSM
        # ring's own version of this call) was retired at R4, 2026-09-24 — see
        # `logbook/` for the FSM-deletion entry.
        self.create_service(InstallSegment, 'trajectory/install_segment',
                            self._svc_install_segment)
        # FIX 3 — one-call guard recovery support. The bridge's /recover calls this
        # FIRST (before CLEAR_ERRORS) so the commanded u0 collapses onto the frozen
        # encoder and the subsequent clear cannot re-latch MAX_DEVIATION.
        self.create_service(Trigger, 'trajectory/reseed_from_measured',
                            self._svc_reseed_from_measured)
        # C-LEVEL-2: re-read config/tilt_calibration.yaml. std_srvs/Trigger, so
        # this service costs no jugglebot_interfaces rebuild of its own (the
        # TrajectoryStatus fields already force one). The Phase-3 acquisition
        # tool calls it after writing the map — that call IS the auto-apply.
        self.create_service(Trigger, 'trajectory/reload_tilt_map',
                            self._svc_reload_tilt_map)
        # BUG-130 / C-LEVEL-1.A (levelling_frame.md, ingest site E9): the six
        # Leg targets of the Levelled Active pose, which the orchestrator
        # fetches in IDLE before every operator `activate` and the bridge
        # sends as can-bridge ACTIVATE_TO. Read-only: installs no plan.
        self.create_service(LevelledActivateTargets,
                            'trajectory/levelled_activate_targets',
                            self._svc_levelled_activate_targets)

        # ── Status + diagnostics publication (5 Hz) ─────────────
        self.status_pub = self.create_publisher(
            TrajectoryStatus, 'trajectory/status', 10)
        self.diagnostics_pub = self.create_publisher(
            DiagnosticStatus, 'trajectory/diagnostics', 10)
        # Accept/reject feedback for timed/catch targets — catch_coordinator_node
        # consumes this in place of the retired MPC-chain ZMQ :5559 feedback
        # (blacklist semantics preserved).
        self.target_feedback_pub = self.create_publisher(
            TargetFeedback, 'trajectory/target_feedback', 10)
        # Feedforward leg torques on leg_torques_diagnostic — the SAME topic name,
        # Float64MultiArray type and semantic (6 leg values, TRUE Nm, extension-
        # positive) that motion_bridge_node published on the retired MPC path, so the
        # rosbag record list / GUI / any consumer see identical data regardless of
        # which producer is live (the two paths are mutually exclusive on :5557).
        # Two publishers on one topic is fine in ROS2 as long as the types match.
        # Published at 5 Hz by _publish_status; the wire truth is the 40 Hz emitter
        # and this is a sample of it (a diagnostic — 5 Hz is plenty).
        self.leg_torques_pub = self.create_publisher(
            Float64MultiArray, 'leg_torques_diagnostic', 10)
        # The live COMMANDED platform position (STOW frame, mm) — the sampled
        # plan state, i.e. exactly what the emitter is streaming, not a
        # measurement. Published on the same 5 Hz status tick.
        #
        # It exists because the displaced toss's throw site A is "wherever the
        # platform actually is" (single-ball-toss Phase E) and NOTHING else on
        # the graph publishes that: trajectory/status carries no pose, mocap's
        # platform body has never been validated live, and a coordinator-side
        # memory of "where I last sent it" goes stale the moment the operator
        # drives with the SpaceMouse or the GUI. A wrong A is not a harmless
        # number — POSITIONING translates the platform TO it before throwing.
        #
        # POSITION ONLY, deliberately. The gravity-levelling correction rewrites
        # the commanded ROTATION and never the position (motion/levelling.py
        # correct_pose), so this 3-vector is identical in the corrected and
        # uncorrected frames and cannot be double-corrected by a consumer that
        # feeds it back in as a request (contract C-LEVEL-1's failure mode).
        # geometry_msgs/Point, not a jugglebot_interfaces type, so adding it
        # needs no interface-package rebuild — a split build of
        # jugglebot_interfaces vs jugglebot is a known silent hazard here.
        self.commanded_position_pub = self.create_publisher(
            Point, 'trajectory/commanded_position', 10)
        # …and the SAME sample with its ORIENTATION, as a geometry_msgs/Pose
        # (2026-08-23). ADDITIVE: `commanded_position` above is unchanged, keeps
        # its type and keeps every consumer it had. A type change on a live topic
        # is silent in ROS 2 — a mismatched subscriber simply never connects —
        # and that read sites the displaced throw, so it does not get to fail
        # quietly.
        #
        # WHY the orientation had to be published. `_toss_already_positioned`
        # (census B1) asks "would commanding this pose move anything?", and with
        # only three of the six components on the wire it could not answer for a
        # TILTED pre-tilt pose — so it refused every tilted release by
        # construction. That refusal cost 0.38 s of throw delay on EVERY cycle of
        # an aimed chain, i.e. on every ILC-primary sitting, which is the single
        # largest cadence item the 2026-08-22 audit found.
        #
        # ONE message, not two topics. The B1 decision needs position and
        # orientation from the SAME plan sample: a torn read across two topics
        # would let a mid-move platform match a target on a stale half.
        #
        # ⚠ THE ORIENTATION IS IN THE **INTENT** FRAME, not the corrected one.
        # `_current_state()` samples the active plan, which was built to the
        # gravity/tilt-CORRECTED target (C-LEVEL-1 ingest E3/E4), so the raw
        # rotation here is `R_gravity @ R_request`. A consumer comparing it
        # against a pose it is about to REQUEST would be comparing two different
        # frames, and its only fixes would be to re-derive the correction on its
        # own side — the cross-node duplication motion/levelling.py exists to
        # delete — or to be handed the intent frame. So the inversion happens
        # HERE, where the correction lives, via levelling.uncorrect_pose. The
        # POSITION is frame-invariant (correct_pose never touches it), so it is
        # bit-identical to the Point above.
        self.commanded_pose_pub = self.create_publisher(
            Pose, 'trajectory/commanded_pose', 10)
        self.create_timer(0.2, self._publish_status)
        # BUG-58: opt-in GC pause probe (default off: nothing installed).
        self._gc_probe = None
        self.declare_parameter('gc_probe', False)
        if bool(self.get_parameter('gc_probe').value):
            self._gc_probe = _gc_probe_mod.GcProbe()
            self._gc_probe.install()
            self.create_timer(1.0, self._gc_probe_tick)   # 1 Hz, not the 40 Hz path
        # Catch-up overrun rule (emitter-process.md Phase E0, owner decision 3):
        # when a tick overruns the next grid instant, run the NEWEST grid
        # instant that has arrived at once (one late frame) instead of
        # skipping to the next one still ahead (a missing frame). Default OFF
        # until a Sitting flies it; the twin check (M4) passed 2026-12-11.
        self.declare_parameter('emit_catch_up', False)
        self._emit_catch_up = bool(self.get_parameter('emit_catch_up').value)
        self._emit_catch_ups = 0          # emitter thread writes; status reads
        self._emit_catch_ups_seen = 0
        # Emitter tick instruments (2026-12-11, observation only): per-tick
        # timing split plus the thread's run delay and context-switch deltas,
        # so a slow tick reads as OS preemption or as a GIL / lock wait. Cost
        # measured at about 11 us per 25 ms tick (p99 14 us). Default ON.
        self.declare_parameter('emitter_tick_instruments', True)
        self._tick_ins = (
            _eti.EmitTickInstruments()
            if bool(self.get_parameter('emitter_tick_instruments').value)
            else None)
        self._slow_tick_log_t = 0.0
        # Stall watchdog with the emitter loop as its heartbeat (BUG-129 tool,
        # same parameter names as teensy_bridge_node). Node default False; the
        # launch file turns it on.
        self._emit_hb = None          # (in_tick, perf_counter ref); see _emit_hb_age_s
        self._stall_wd = None
        self.declare_parameter('stall_watchdog', False)
        self.declare_parameter('stall_watchdog_timeout_s', 0.03)
        self.declare_parameter('stall_watchdog_dir', '')   # '' = <repo>/temp/logs
        self._stall_watchdog_start()
        # Re-measure the ROS↔perf clock offset every REFRESH_PERIOD_S to track
        # drift (cadence shared with catch_coordinator_node via
        # jugglebot.clock_offset). NOTE: since the lead_time_s interface change
        # the timed_target service no longer converts through it (relative lead,
        # perf-anchored at handler entry) — the offset is retained,
        # consumer-less, for any future ROS-clock-timed surface.
        self.create_timer(clock_offset.REFRESH_PERIOD_S,
                          self._refresh_clock_offset)

        # ── Planner warm-up (one-shot, on the EXECUTOR thread) ──
        # A timer and not a call from here: __init__ runs in every test that
        # builds a node and in every tool that imports one, while only a node
        # that is actually SPINNING — i.e. a launched one — is about to be asked
        # for a cycle. The timer puts the cost exactly there. It cancels itself on
        # its first tick (`_warm_planner_once`), so the solve happens once per
        # process and never on the emitter thread.
        self._warmup_timer = None
        self._warmup_timer = self.create_timer(
            _PLANNER_WARMUP_DELAY_S, self._warm_planner_once)

        # ── Segment solver (install_segment's planner process) ──
        # Built BEFORE the emitter starts: the worker's spawn is a 0.6 ms
        # posix_spawn (no fork of this multithreaded process) and it becomes READY
        # ~0.33 s later; installs before that are refused SOLVER_UNAVAILABLE
        # ("worker starting"), never solved in-process.  `segment_solver` is the
        # test seam (any object with solve/poll_health/close).
        self._solve_seq = 0
        self._solves_in_flight = 0   # install solves between request and reply
        # FEAT-31: SCHED_FIFO priority the WORKER asks for (fail-open to CFS; the
        # outcome rides the READY log line).  0 = off = the worker never calls
        # sched_setscheduler.  DEFAULT OFF since the 2026-10-28 22:26 Sitting:
        # the FIFO worker stalled the setpoint stream >70 ms during CATCH
        # solves -> firmware STOP -> hand MAX_DEVIATION E-stop (3 of 5 goals).
        # Re-enable (sk_solver.WORKER_RT_PRIORITY) only with a CPU partition
        # that keeps the worker off every core trajectory_node and
        # teensy_bridge_node can run on; see
        # logbook/2026-10-28-jb95-solver-worker-sched-fifo.md.
        self.declare_parameter('solver_rt_priority', 0)
        self._solver_rt_priority = max(
            0, int(self.get_parameter('solver_rt_priority').value))
        self._segment_solver = (
            segment_solver if segment_solver is not None
            else _default_segment_solver_factory(
                python=sys.executable, sys_path=list(sys.path), env=None,
                log=self._solver_log,
                expected_executor_file=sk_exec.__file__,
                rt_priority=self._solver_rt_priority,
                **({'cpus': self._solver_cpus} if self._solver_cpus else {})))

        # BUG-58 gc_freeze (node default OFF, launch default ON since 2026-12-01): everything built so far is
        # permanent; the emitter thread starts after.
        self.declare_parameter('gc_freeze', False)
        if bool(self.get_parameter('gc_freeze').value):
            n, th = _tuning.freeze_gc()
            if self._gc_probe is not None:
                self._gc_probe.note_frozen(n)
            self.get_logger().info(
                'BUG-58 gc_freeze ON: trajectory_node froze %d objects, gc '
                'thresholds %r' % (n, th))

        if start_emitter:
            self._start_emitter()

        # ── BLAS thread-pool self-check ────────────────────────────────
        # This node owns BOTH the planner and the 40 Hz emitter the can-bridge's
        # 250 ms SETPOINT_STALE watchdog watches, so an uncapped OpenBLAS pool starves
        # the wire from inside this very process (measured 2026-09-06: three busy
        # cores of six take plan_cycle from ~200 ms to 1350-2314 ms and gap the
        # emitter 225-942 ms). The cap itself has to be set before numpy is
        # imported, i.e. in jugglebot_launch.py's additional_env; all this can do
        # is read back whether it landed and say so.
        self._blas_threads, self._blas_source = blas_threads.check_blas_threads(
            self.get_logger(), 'trajectory_node')

        self.get_logger().info(
            f"trajectory up: {1.0 / hw.JB_TRAJ_KNOT_DT_S:.0f} Hz stream on :5557"
            f" · {blas_threads.format_blas_short(self._blas_threads)}"
            f" · pre/post-release hold "
            f"{self._segment_cfg.pre_release_hold_s:.3f}/"
            f"{self._segment_cfg.post_release_hold_s:.3f} s"
            f" · planner_mode default {self._segment_cfg.planner_mode}"
            f" · release_acc_step {self._segment_cfg.release_acc_step}")
        self.get_logger().debug(
            f"trajectory_node up: stream modes={sorted(self._stream_modes)}, "
            f"go_home={self._go_home_duration_s}s")

    def _solver_log(self, level: str, msg: str) -> None:
        """The segment solver's log sink.  ONE severity per call site (Foxy's
        rclpy raises ValueError if a call site's severity changes), hence three
        branches rather than ``getattr(logger, level)``.  READY (pid, executor
        file, BLAS threads, ``sched=FIFO/10 cpus=1-5`` or ``sched=CFS (<reason>)``)
        arrives here at INFO from the solver; a BLAS count other than 1, or an
        RT request (``solver_rt_priority`` > 0) that left the worker on CFS,
        arrives at WARNING (once, from the solver's READY)."""
        if level == 'error':
            self.get_logger().error(msg)
        elif level == 'warning':
            self.get_logger().warning(msg)
        else:
            self.get_logger().info(msg)

    # ═══════════════════════════════════════════════════════════
    # Planner warm-up (one-shot, at node start)
    # ═══════════════════════════════════════════════════════════

    def _warm_planner_once(self) -> float:
        """Solve ONE throwaway unified window at node start. Returns wall time (s).

        **The first ``plan_cycle`` in a process is not the same cost as the
        rest.** One-off work — numpy's first pass through each of the QP's
        thousands of small calls, the solver's first factorisation,
        ``validate_cycle``'s first walk of every gate — is paid by whichever
        caller happens to be first, and on 2026-09-06 that caller was the bench
        driver: the session's first two ``trajectory/plan_cycle`` solves measured
        **2158.89 ms and 2021.16 ms** (``/trajectory/status.cycle_plan_wall_ms``)
        against **190-250 ms** for the same request measured today under the same
        session load (``tools/probes/emitter_gap_under_solve.py``, three runs).
        A solve that long starves the executor long enough for the can-bridge's
        250 ms setpoint watchdog (``SETPOINT_STALENESS_US``) to latch
        ``SETPOINT_STALE`` — which it did, twice, E-STOPping a rung mid-ladder.

        ``reload_coordinator_node._unified_warm_planner`` already does this for a
        TossContinuous session (its own first joined solve measured 3267 ms cold
        against a 424 ms warm median), but a bench driver calls this node's
        service DIRECTLY and never goes through the coordinator, so that path had
        no warm-up at all. This is the same medicine at the other door.

        **BUT THE COLD PENALTY MEASURED HERE IS ~5 ms, NOT SECONDS — so this is
        insurance, not the explanation.** Measured 2026-09-06 on this Jetson
        (``/tmp/probe_warmup.py``, a FRESH child process per measurement, 3 cold +
        3 warm, sitting limits, the same 1.4 s SETTLE): first solve in a cold
        process 185.4-191.0 ms against a 178.9-193.2 ms second solve in the same
        process, and 181.2-183.3 ms for the first solve behind this warm-up. The
        one-off cost this removes is a few ms because everything expensive —
        numpy, the module imports, the first array work — is already paid by node
        construction and the seeding hold. So the 2026-09-06 2 s solves are NOT a
        cold planner; the probe's contention sweep (~2.2 s at 2-way CPU
        oversubscription, ~5 s at 3-way) still explains them and the fix for that
        lives elsewhere. This stays because ~185 ms spent at start-up, where
        nothing is armed and nothing is streaming, is a price worth paying to take
        the class off the table entirely.

        **It commands nothing and installs nothing.** A synthetic rest state at
        the cycle's own settle height, a lateral carry of
        :data:`_PLANNER_WARMUP_DX_MM`, and the result is dropped on the floor:
        ``_install`` is not called, ``self._cycle`` is not touched, and nothing
        here reads the live commanded state — so a warm-up that runs while the
        node is already seeded still cannot move a knot. The limits and the
        geometry are the node's OWN, so the warm pass walks the same shapes and
        the same gate branches the live solve will.

        **A failure is swallowed with a WARN**, for the same reason the
        coordinator's is: a warm-up that cannot run must never cost a session. It
        only costs the first cycle its margin, which is exactly the pre-warm-up
        behaviour.

        Runs on the EXECUTOR thread (a one-shot timer created in ``__init__``),
        never on the emitter thread — the 40 Hz wire is a separate thread and is
        not delayed by this. It cancels its own timer FIRST, so an exception
        cannot leave a multi-second solve re-firing every
        :data:`_PLANNER_WARMUP_DELAY_S`.
        """
        timer, self._warmup_timer = self._warmup_timer, None
        if timer is not None:
            try:
                timer.cancel()
            except Exception:  # noqa: BLE001 — a cancel failure must not raise here
                pass
        t0 = time.perf_counter()
        try:
            cfg = uc.cr.RealizeConfig()
            # The level slider↔cup map through the planner's own export rather
            # than re-derived here — a second spelling of it is how a rest height
            # drifts out of the cup box it has to sit in.
            hand_rev = uc.hand_rev_for_cup_z(uc.SETTLE_CUP_Z_MM, cfg)
            pose = np.array([0.0, 0.0, float(cfg.active_z_mm), 0.0, 0.0, 0.0])
            cup = uc.cup_state_from_platform(pose, hand_rev, cfg)
            goals = uc.CycleGoals(
                period_s=_PLANNER_WARMUP_PERIOD_S,
                settle_site_mm=np.array(
                    [cup[0] + _PLANNER_WARMUP_DX_MM, cup[1], cup[2]]),
                banking_enabled=True)
            uc.plan_cycle(uc.SETTLE, goals,
                          uc.CycleState.at_rest(pose, hand_rev, cfg),
                          self._limits, self._geom)
        except Exception as exc:  # noqa: BLE001 — a warm-up must never stop the node
            elapsed = time.perf_counter() - t0
            self.get_logger().warning(
                'planner warm-up did not complete after %.0f ms (%s) — the first '
                'plan_cycle of this process pays the cold-solve cost (~2 s '
                'measured 2026-09-06) and can starve the 250 ms setpoint '
                'watchdog; every later solve is unaffected' % (elapsed * 1e3, exc))
            return elapsed
        elapsed = time.perf_counter() - t0
        self.get_logger().info(
            'planner warm-up done (%.0f ms) — first plan solves at full speed'
            % (elapsed * 1e3,))
        self._warm_segment_solver()
        return elapsed

    def _warm_segment_solver(self) -> None:
        """Warm the segment-solver WORKER through the same seam live installs use.

        The ``plan_cycle`` pass above warms THIS interpreter, which no longer runs
        ``install_segment``; the worker is a separate process with its own ~5 ms
        cold penalty.  One throwaway REST from a synthetic rest state is solved
        THERE, its reply is dropped, and nothing is installed (``_install`` is
        never reached, ``self._cycle`` is untouched, no wire-visible effect).
        Skipped for a solver with no pid (the in-process test double shares this
        interpreter, already warm).  A failure is swallowed with a WARN: it only
        costs the first live install its margin.
        """
        solver = self._segment_solver
        if getattr(solver, 'pid', None) is None:
            return
        try:
            wait_ready = getattr(solver, 'wait_ready', None)
            if wait_ready is not None:
                wait_ready(5.0)
            cfg = uc.cr.RealizeConfig()
            hand_rev = uc.hand_rev_for_cup_z(uc.SETTLE_CUP_Z_MM, cfg)
            pose = np.array([0.0, 0.0, float(cfg.active_z_mm), 0.0, 0.0, 0.0])
            cup = uc.cup_state_from_platform(pose, hand_rev, cfg)
            now = time.perf_counter()
            self._solve_seq += 1
            reply = solver.solve(sk_solver.SegmentSolveRequest(
                seq=self._solve_seq, record=None,
                seed_rest=uc.CycleState.at_rest(pose, hand_rev, cfg),
                kind=sk_seg.REST,
                terminal=sk_seg.RestTerminal(
                    rest_site_mm=np.array([cup[0] + _PLANNER_WARMUP_DX_MM,
                                           cup[1], cup[2]]),
                    t_rest_s=now + _PLANNER_WARMUP_PERIOD_S),
                t_now_s=now, lead_s=self._segment_lead_s,
                cfg=self._segment_cfg, limits=self._limits, geom=self._geom,
                warm_start=None, reserve_fresh_lead=False,
                deadline_s=now + 10.0))
            unavailable = (reply.result.code == SOLVER_UNAVAILABLE)
            detail = reply.result.message
        except Exception as exc:  # noqa: BLE001 — a warm-up must never stop the node
            unavailable, detail = True, str(exc)
        if unavailable:
            self.get_logger().warning(
                'segment-solver warm-up did not run (%s) — the first live '
                'install pays the worker cold-solve cost (~5 ms)' % (detail,))

    # ═══════════════════════════════════════════════════════════
    # Emitter thread (dedicated; absolute-deadline 40 Hz)
    # ═══════════════════════════════════════════════════════════

    def _start_emitter(self) -> None:
        self._emit_stop.clear()
        self._emit_thread = threading.Thread(
            target=self._emitter_loop, name='trajectory_emitter', daemon=True)
        self._emit_thread.start()

    def _emitter_loop(self) -> None:
        # Bind the PUB INSIDE the thread (sole-binder interlock). A bind failure
        # ⇒ something else already owns :5557; refuse to start rather than fight
        # the wire. (Until 2026-09-01 that "something else" was run_mpc.py, now
        # deleted — so a failure here is a stale trajectory_node or a stray
        # process.)
        try:
            self._pub = (self._pub_factory() if self._pub_factory is not None
                         else SetpointCommandPub())
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(
                "trajectory_node: could not bind the :5557 command PUB "
                f"({e}). Another process already owns that address — most "
                "likely a stale trajectory_node. The emitter will NOT start; "
                "stop the other process and relaunch. Shutting the node down "
                "(exit code 1) so the launch shows it.")
            # BUG-96: a node that cannot emit has no purpose. Record the failure
            # and stop the executor (sys.exit here would only end this thread);
            # main() turns the flag into a non-zero exit. Only reachable before
            # the first setpoint, so no stream is interrupted.
            self.emitter_bind_failed = True
            try:
                if rclpy.ok():
                    rclpy.shutdown()
            except Exception:  # noqa: BLE001
                pass
            finally:
                # Set AFTER the flag and the shutdown, whichever way they went.
                self._emit_bind_done.set()
            return
        self._emit_bind_done.set()

        # The emitter period IS the knot spacing: the can-hub firmware pins its
        # segment time to 25 ms, so this MUST match hw.JB_TRAJ_KNOT_DT_S (the dt
        # the KnotEmitter samples the plan at). Derive it — never hardcode 40 Hz.
        #
        # ABSOLUTE GRID (C2FF spec, 2026-09-14): next_deadline is always an exact
        # multiple of `period` (see `_ceil_to_grid`). The loop's OWN first
        # deadline snaps onto that grid rather than starting at perf_counter()'s
        # arbitrary phase, so it agrees — with no cross-thread coordination
        # needed — with every plan install's grid-snapped t0
        # (`_snap_t0_to_grid`).
        period = hw.JB_TRAJ_KNOT_DT_S
        next_deadline = _ceil_to_grid(time.perf_counter(), period)
        ti = self._tick_ins
        if ti is not None:
            ti.open_thread()   # once, here: /proc/thread-self names this thread
        try:
            while not self._emit_stop.is_set():
                t_k = next_deadline
                wake = time.perf_counter()
                self._emit_hb = (True, wake)           # watchdog heartbeat: in a tick
                if ti is not None:
                    ti.begin(t_k, wake)
                try:
                    self._emit_once(t_k, wake=wake)
                except Exception as e:  # noqa: BLE001 — one frame must not kill the loop
                    self.get_logger().error(
                        f"emitter tick error (contained): {e}",
                        throttle_duration_sec=1.0)
                if ti is not None:
                    ti.end()
                next_deadline += period
                now_end = time.perf_counter()
                sleep_dt = next_deadline - now_end
                if sleep_dt > 0:
                    self._emit_hb = (False, next_deadline)   # asleep until then
                    self._emit_stop.wait(sleep_dt)
                elif self._emit_catch_up:
                    # Overrun, CATCH-UP rule (flag `emit_catch_up`): run the
                    # newest grid instant that has arrived NOW, stamped on its
                    # own grid time (`_catch_up_deadline`: never one still
                    # ahead, so BUG-110's early frame cannot recur; at most
                    # one overdue frame per overrun, then the loop is back on
                    # the grid). A tick delay becomes ONE late frame, which
                    # the firmware's cover absorbs, instead of a missing one
                    # whose successor arrives a Knot later. No wait, so the
                    # stop event is checked by the loop condition only.
                    next_deadline = _catch_up_deadline(
                        next_deadline, now_end, period)
                    self._emit_catch_ups += 1
                    if ti is not None:
                        ti.catch_up()
                else:
                    # Overrun: SKIP forward to the next un-missed grid index —
                    # NEVER reset to an arbitrary `now` phase. `_ceil_to_grid`
                    # on the SAME fixed grid (G=0) both catches up and stays
                    # phase-locked; re-phasing (the pre-2026-09-14 behaviour)
                    # is exactly the off-knot sampling the C2FF probe measured
                    # as 299-679 rev/s^2 hand accel steps at every 25 ms frame
                    # boundary.
                    next_deadline = _ceil_to_grid(time.perf_counter(), period)
                    self._emit_hb = (False, next_deadline)
                    # ...then WAIT for that knot, exactly as the on-time
                    # branch does (BUG-110). The snapped deadline is up to one
                    # period in the future; emitting it at once published a
                    # frame up to 25 ms before (its stamp - emit lead), and
                    # the bridge's newest-only drain (teensy_bridge_node
                    # recv_latest) then forwarded that not-yet-due frame and
                    # discarded the late, due one, so the firmware's cover ran
                    # out (2026-11-18: 3 Attempt-ending STOPs). Interruptible:
                    # a stop ends the loop without emitting.
                    sleep_dt = next_deadline - time.perf_counter()
                    if sleep_dt > 0:
                        self._emit_stop.wait(sleep_dt)
        finally:
            self._emit_hb = None
            if ti is not None:
                ti.close()
            try:
                self._pub.close()
            except Exception:  # noqa: BLE001
                pass

    def _emit_hb_age_s(self):
        """Stall-watchdog heartbeat: seconds the emitter is OVERDUE, None when
        the loop is not running. Watchdog thread only; lock-free (one tuple read).

        In a tick: seconds since the wake (a normal tick is a few ms, and the
        watchdog only withholds its re-arm past ``period_s``, 5 ms at the 30 ms
        timeout; it dumps only when that persists for the whole timeout). Asleep:
        seconds past the grid instant the loop should have woken at, so the
        normal 25 ms sleep reads 0 and never counts as a stall.
        """
        hb = self._emit_hb
        if hb is None:
            return None
        in_tick, ref = hb
        age = time.perf_counter() - ref
        return age if in_tick else max(0.0, age)

    def _emit_once(self, now: float, *, wake=None) -> None:
        """Emit one knot frame for THIS TICK'S GRID KNOT ``now`` (perf_counter,
        an exact multiple of ``hw.JB_TRAJ_KNOT_DT_S`` — see ``_ceil_to_grid``).
        Public for tests.

        ``now`` here is ``t_k``, the absolute grid instant ``_emitter_loop``
        scheduled this tick for — NOT necessarily the wall-clock instant this
        method actually runs at (a late tick still names its own ``t_k``, never
        the real late time; see the C2FF spec's "never re-phase"). The frame
        this method builds targets the LEAD knot ``T = t_k + L``
        (``L = trajectory_op.emit_lead_knots x knot_dt_s``), stamped with
        ``T``'s own CLOCK_REALTIME microseconds — the wire's play-time
        authority, not the transport-arrival timing FW 21 used.

        Publish-first ordering (C3): sample + publish this tick's knot from the plan
        installed on a PRIOR tick, THEN run the pending-stop retry and follower
        replan (which install the plan the NEXT tick samples). The knot publish never
        waits on any planning, so a slow (or raising) replan can never delay or gap
        the wire stream — the fix for the S3 44-146 ms emit gaps that fed the
        firmware decay→sprint bursts. Cost: one tick (25 ms) of stick→platform
        latency, accepted. C2 is preserved — the follower still seeds from the active
        plan sampled at its seed time (``_current_state``) and installs with
        ``t0 = seed_mono``; the reorder changes only WHEN the install lands (after
        this tick's publish), not the seeding rule.
        """
        # Jitter diagnostic (gap-diag): measured on the loop's REAL wake instant
        # (`wake`), never on the grid knot — a grid-knot gap is 25 ms by
        # construction and would blind max_emit_gap_ms (skills_plan_bench G3).
        # Direct test callers pass no `wake`, so their `now` stands in.
        t_wake = now if wake is None else float(wake)
        if self._last_emit_mono is not None:
            self._max_emit_gap_s = max(self._max_emit_gap_s,
                                       t_wake - self._last_emit_mono)
        self._last_emit_mono = t_wake

        ti = self._tick_ins
        if ti is not None:
            ti.t_lock0 = time.perf_counter()
        with self._plan_lock:
            if ti is not None:
                ti.t_lock1 = time.perf_counter()
            head = self._active_plan
            plan, t0 = self._stream_plan_locked()
            streaming = self._streaming and self._seeded
            mode = self._current_mode
            # The claim `_install_stop_at_wire_horizon` reads: from here on an
            # install can only reach the ticks AFTER this one.
            self._emit_claimed_t_k = now
        if not streaming or plan is None or t0 is None:
            return

        # ── Sample + publish FIRST (before any planning) ──
        # T = t_k + L: the frame names a knot L ticks AHEAD of this one, so the
        # firmware always has the next span queued before it needs it (the
        # C2FF spec's phase-locked, knot-aligned frame). tau is plan time, same
        # as always — T - t0, not t_k - t0.
        lead = float(sk_exec.EMIT_LEAD_KNOTS) * self._limits.knot_dt_s
        knot_time = now + lead
        tau = knot_time - t0
        knot_epoch_us = self._perf_to_epoch_us(knot_time)
        frame = self._emitter.frame(plan, tau, self._seq,
                                    knot_epoch_us=knot_epoch_us)
        if (plan is not head and tau > (self._emitter.frame_knots - 1)
                * self._limits.knot_dt_s):
            # I-INSTALL-1: every sample this and later frames take (u0..u[N-1],
            # N = frame_knots, 3 by default so tau > 2 dt) is past the head's
            # origin, so the handoff view is spent. Drop it only if it is still
            # the one this frame sampled.
            with self._plan_lock:
                if self._handoff is plan:
                    self._handoff = None
        motor_rev = np.asarray(frame['motor_rev'], dtype=float)

        # Defence-in-depth step bound, per elapsed Knot (the gate should already
        # prevent this; this is the last line before the wire). On violation:
        # freeze to a hold at the last good pose and skip this frame. The next
        # tick (2 Knots after the last shipped frame) emits the hold (u0 == last
        # good, zero step) so streaming resumes within about 50 ms, far inside
        # the 250 ms staleness window.
        #
        # Both bounds are one-Knot velocity bounds times the Knots elapsed since
        # the last SHIPPED frame (`_emit_step_knots`, capped at
        # `_emit_step_cap`: frame depth minus 1): a skipped tick or a freeze tick puts 2 Knots
        # between the frames compared, and a 1-Knot bound then trips on a
        # continuous plan (2026-12-06 Event B). The rates never change.
        step_knots = _emit_step_knots(
            now, self._last_ship_t_k, self._limits.knot_dt_s,
            _emit_step_cap(self._emitter.frame_knots))
        if self._last_motor_rev is not None:
            step = float(np.max(np.abs(motor_rev - self._last_motor_rev)))
            leg_bound = self._limits.max_step_rev * step_knots
            if step > leg_bound:
                self._last_rejection = (
                    f"emitter step {step:.3f} rev > {leg_bound:.3f} "
                    f"bound ({step_knots} knot): froze to hold")
                self.get_logger().error(
                    self._last_rejection, throttle_duration_sec=1.0)
                # Exempt from the planner gate on purpose: this backstop must
                # NEVER raise, so install the hold DIRECTLY. self._last_pose is a
                # known-good, already-gated pose (the last frame we shipped).
                with self._plan_lock:
                    self._active_plan = HoldPlan(self._last_pose)
                    self._plan_t0 = now
                return

        # The 7th-channel twin of the leg backstop, with its OWN bound from the
        # same chain as the pump's hand step gate (hand_vel_limit_rps × knot_dt
        # — the leg backstop likewise reuses the leg pump gate's max_step_rev;
        # never a second invented number). Prior clears on a hand-less frame,
        # mirroring the pump's hand-absent-gap rule. The freeze installs a
        # HoldPlan, which carries no hand track, so recovery frames are
        # hand-less by construction.
        hand_rev = frame.get('hand_rev')
        if hand_rev is not None and self._last_hand_rev is not None:
            hand_bound = (self._limits.hand_vel_limit_rps
                          * self._limits.knot_dt_s * step_knots)
            hand_step = abs(float(hand_rev) - self._last_hand_rev)
            if hand_step > hand_bound:
                self._last_rejection = (
                    f"emitter hand step {hand_step:.3f} rev > {hand_bound:.3f} "
                    f"bound ({step_knots} knot): froze to hold")
                self.get_logger().error(
                    self._last_rejection, throttle_duration_sec=1.0)
                with self._plan_lock:
                    self._active_plan = HoldPlan(self._last_pose)
                    self._plan_t0 = now
                return

        if ti is not None:
            ti.t_pre_send = time.perf_counter()
        self._pub.send(frame)
        if ti is not None:
            ti.t_post_send = time.perf_counter()
        self._last_motor_rev = motor_rev
        self._last_hand_rev = float(hand_rev) if hand_rev is not None else None
        self._last_ship_t_k = now
        self._last_pose = np.asarray(frame['pose_6dof'], dtype=float)
        # Stash (only) the FF torque vector this frame shipped, for the 5 Hz
        # leg_torques_diagnostic republish (_publish_status). This is the ONLY
        # work the 40 Hz hot path does for that diagnostic: a plain reference
        # assignment (GIL-atomic; no lock, no copy — the reader never mutates it).
        # `frame['torque_Nm']` is a fresh (6,) array per emitter frame — exact
        # zeros when the FF master flag is off, nonzero gravity FF when on.
        self._last_torque_Nm = frame['torque_Nm']
        self._seq += 1
        # Pass the plan this frame was sampled FROM: an install on the service thread
        # can swap the active plan (and reset the accumulators) between the frame
        # sample above and this call, and a stale frame must not contaminate the new
        # move's realized window (the install-straddle finding).
        # While a StreamHandoff is pending the frame samples the RUNNING record,
        # not the new head: skip, so the new move's realized peaks are not seeded
        # with the REST tail (/diagnose observability only).
        if plan is head:
            self._track_realized_peaks(frame, head)

        # ── Post-publish planning: pending-stop retry then follower replan ──
        # Bounded (A4 max_iters, contained exceptions) so the worst block stays far
        # under the ~117 ms firmware decay→sprint threshold; whatever installs here
        # is what the NEXT tick samples. Timed for the follow-block diagnostic.
        block_t0 = time.perf_counter()
        try:
            self._post_publish_planning(now, mode)
        except Exception as e:  # noqa: BLE001 — planning must never kill the stream
            self.get_logger().error(
                f"post-publish planning error (contained): {e}",
                throttle_duration_sec=1.0)
        self._max_follow_block_s = max(self._max_follow_block_s,
                                       time.perf_counter() - block_t0)

    def _post_publish_planning(self, now: float, mode: str) -> None:
        """Run this tick's planning AFTER the knot is on the wire (C3).

        Pending graceful-stop retry (any streaming mode) then the follower replan
        (follower modes only). Each installs the plan the next tick samples.
        """
        # FIX 1 — while a guard E-STOP is latched, run NO new re-planning: the emitter
        # (caller) still publishes this tick's frame, and it plays out the PROFILED
        # DESCENT the latch edge installed — walking u0 DOWN onto the frozen encoder,
        # each knot inside the pump step gate — but no follower replan or pending-stop
        # retry may SUPERSEDE that descent. Without this, the follower would keep
        # chasing the latest SpaceMouse target and re-diverge u0 the instant a clear
        # released the latch. The installed descent itself advances u0 (that IS the
        # command-space collapse); it is the re-planning, not the emitter, that freezes.
        if self._guard_frozen or self._lane_frozen:
            return
        if self._pending_stop:
            self._retry_pending_stop(now)
        if mode in _FOLLOWER_MODES:
            try:
                self._follower_tick(now)
            except Exception as e:  # noqa: BLE001 — one replan must not kill streaming
                self.get_logger().error(
                    f"follower tick error (contained): {e}",
                    throttle_duration_sec=1.0)

    def _retry_pending_stop(self, now: float) -> None:
        """Retry the deferred graceful stop from the live (decaying) state.

        A stop was requested (mode-exit mid-move, follower input-loss, or an A3
        escalation) but build_graceful_stop rejected the seed then — a near-boundary
        outward-moving state whose decel overshoot (~0.2·v·T) exceeds its boundary
        margin. The platform's velocity decays under the still-running gated plan, so
        retry from the live state until it converges (a few ticks), then install and
        clear the flag. Bounded by ``_STOP_RETRY_ITERS`` (A4).

        Escalation backstop (A3): while the escalation latch is set, count the
        consecutive failed builds; after ``_ESCALATE_HOLD_TICKS`` install a HoldPlan
        at the last emitted (known-good) pose DIRECTLY — a corrupt seed that never
        becomes stoppable still gets a terminal, loud action instead of a silent
        never-ending keep-last.
        """
        try:
            # Seeded and installed at the wire horizon (I-INSTALL-1, P3).
            self._install_stop_at_wire_horizon(
                lambda seed: planner.build_graceful_stop(
                    seed, self._limits, self._geom,
                    max_iters=_STOP_RETRY_ITERS))
        except TrajectoryInfeasible:
            # Still overshooting / spatially infeasible — keep the gated plan.
            if self._escalation_stop:
                self._escalate_stop_fail_count += 1
                if self._escalate_stop_fail_count >= _ESCALATE_HOLD_TICKS:
                    with self._plan_lock:
                        self._active_plan = HoldPlan(self._last_pose)
                        self._plan_t0 = now
                    self._escalate_stop_fail_count = 0
                    self.get_logger().error(
                        "escalation stop did not converge — holding at the last "
                        "emitted pose (corrupt-seed backstop)",
                        throttle_duration_sec=1.0)
            return
        self._pending_stop = False
        self._escalate_stop_fail_count = 0
        # Latch input-loss too so the follower branch below doesn't immediately
        # re-stop (a fresh target un-latches it — unless the escalation latch holds).
        self._follower_input_lost = True
        self.get_logger().info(
            "pending graceful stop converged — installed (move silenced)")

    def _track_realized_peaks(self, frame: dict, sampled_plan) -> None:
        """Update the per-move realized leg peaks from an emitted knot frame.

        The emitted ``vel_mm_s`` / ``acc_mm_s2`` are the exact leg vel/acc the wire
        carries (analytic, via the emitter's Jacobian chain); realized jerk is the
        40 Hz tick difference of the emitted leg accel — a coarse (knot-rate) proxy
        for what the Teensy Hermite reproduces between knots, distinct from the gate's
        fine-sampled PREDICTED jerk. Reset per install (see ``_install``). This is the
        Phase-4 ramp-observability signal (`/diagnose` reads it back from the rosbag).

        The accumulation runs under ``_plan_lock`` and is SKIPPED if ``sampled_plan``
        is no longer the active plan: an install between the frame sample and here has
        already reset the accumulators for the new move, so folding this old-plan
        frame in would report a stale sample as the new move's peak (and would also
        race the install's reset of ``_prev_frame_leg_acc``).
        """
        leg_acc = np.asarray(frame['acc_mm_s2'], dtype=float)
        with self._plan_lock:
            if self._active_plan is not sampled_plan:
                return
            leg_vel = np.abs(np.asarray(frame['vel_mm_s'], dtype=float))
            self._run_peak_vel_mmps = max(self._run_peak_vel_mmps,
                                          float(np.max(leg_vel)))
            self._run_peak_acc_mmps2 = max(self._run_peak_acc_mmps2,
                                           float(np.max(np.abs(leg_acc))))
            if self._prev_frame_leg_acc is not None and self._emitter._dt > 0.0:
                jerk = np.abs(leg_acc - self._prev_frame_leg_acc) / self._emitter._dt
                self._run_peak_jerk_mmps3 = max(self._run_peak_jerk_mmps3,
                                                float(np.max(jerk)))
            self._prev_frame_leg_acc = leg_acc

    # ═══════════════════════════════════════════════════════════
    # Subscriptions
    # ═══════════════════════════════════════════════════════════

    def _install_graceful_stop(self, context: str) -> None:
        """Install a graceful decel-to-rest from the LIVE commanded state — a C2
        duration-stretched stop that decelerates IN PLACE (never runs on to the old
        target). Shared by the mode-transition mid-move path (``_on_control_mode``)
        and the catch-armed latch edges (``_svc_arm_catch``): both must silence an
        in-flight move at the transition without a command discontinuity, and both do
        it identically. On a near-boundary outward-moving seed the in-place stop may
        not yet be in-stroke; flag a pending stop so ``_emit_once`` retries from the
        decaying live state rather than latching failure (the move keeps running under
        its still-gated plan meanwhile)."""
        try:
            # Seeded and installed at the wire horizon (I-INSTALL-1, P3).
            self._install_stop_at_wire_horizon(
                lambda seed: planner.build_graceful_stop(
                    seed, self._limits, self._geom,
                    max_iters=_STOP_RETRY_ITERS))
            self.get_logger().info(
                f"{context} mid-move — installed a graceful stop (move silenced)")
        except TrajectoryInfeasible as e:
            self._request_pending_stop(str(e))

    def _on_control_mode(self, msg) -> None:
        mode = str(msg.data)
        if mode == self._current_mode:
            return
        # SAFETY (reload-action-catch-latch): the catch-armed latch is owned by the RELOAD
        # action, which runs ENTIRELY within TRAJECTORY. Any mode transition therefore means
        # the reload is no longer active — an E-STOP to STANDBY, an operator abort/deactivate,
        # or the action dying without lowering the latch. Force-disarm here, restoring the
        # safety the retired CATCH mode gave for free (the old gate was `_current_mode !=
        # CATCH`, so leaving CATCH inherently disarmed the catch). Without this a stuck-armed
        # latch would let a stray `catch/dynamic_target` install a `build_catch` reach with no
        # reload in progress ("catch fires when it shouldn't"). Clear the flag + release the
        # freeze window here (mirrors the disarm edge in `_svc_arm_catch`); an in-flight catch
        # reach is silenced by the mid-move graceful-stop (leaving a motion mode) or the
        # emitter-silence (leaving the stream set) logic in the branches below.
        if self._catch_armed:
            self._catch_armed = False
            self._catch_arrival_perf = None
            self._catch_envelope_center = None
            self.get_logger().info(
                f"catch latch force-disarmed on mode change "
                f"{self._current_mode}→{mode}")
        # C-REACH-1: drop any pending catch/reach_center declaration on EVERY mode
        # change (not only when armed — a declaration published by a coordinator
        # that then died before arming would otherwise outlive its goal and centre
        # the NEXT catch). Same force-disarm doctrine as the latch above.
        self._pending_reach_center = None
        # A3: the escalation + pending-stop latches are cleared on ANY mode change,
        # BEFORE the mid-move stop logic below (which independently re-requests a stop
        # if this transition needs one). A mode change is a fresh context — a stale
        # escalation/pending stop from the prior mode must not leak across it. The
        # clear is done ATOMICALLY
        # with the _current_mode write under _plan_lock (in both branches below) so a
        # follower escalation racing this exit on the emitter thread — its follow() in
        # flight — cannot re-latch the flags into the new mode: _enter_escalation_stop
        # re-checks the mode under the same lock and refuses once we have left.
        if mode in self._stream_modes:
            # Leaving a motion mode (TRAJECTORY / a follower) for a non-motion
            # streaming mode (STANDBY) while a move is in flight: STANDBY silences
            # commands but keeps streaming, so the in-flight move must be stopped
            # with a C2 decel-to-rest rather than run on to its target. Snapshot
            # this BEFORE mutating _current_mode; _active_move_in_flight locks
            # itself.
            prev_mode = self._current_mode
            move_in_flight = self._active_move_in_flight()
            leaving_motion_move = (
                prev_mode in _MOTION_MODES and mode not in _MOTION_MODES
                and move_in_flight)
            entering_follower = (mode in _FOLLOWER_MODES and mode != prev_mode)
            # Streaming-state writes go under _plan_lock: the emitter thread
            # snapshots _streaming/_seeded under it in _emit_once, so an unlocked
            # write could tear against that snapshot.
            with self._plan_lock:
                self._current_mode = mode
                self._streaming = True
                self._escalation_stop = False
                self._escalate_stop_fail_count = 0
                self._pending_stop = False
            if entering_follower:
                # Drop any stale target/last-target so the first target of this
                # session always replans (never deadbanded against a prior session).
                self._follower.reset()
                self._follower_target = None
                self._follower_input_lost = False
                # Start the input-loss grace clock: a None target is not "input
                # loss" until this window elapses since entry (before the first
                # SpaceMouse frame even arrives).
                self._follower_entry_mono = time.perf_counter()
            if leaving_motion_move:
                # Sample the live (moving) state and install a graceful stop: a
                # duration-stretched decel-to-rest that lengthens its horizon until
                # the gate passes, so a mid-move mode change no longer falls through to
                # "let the move complete". The stop decelerates in place (never runs on
                # to the old target). _current_state/_install lock themselves.
                self._install_graceful_stop(f"changed mode {prev_mode}→{mode}")
            # Seed a hold at the MEASURED pose on stream start (never nominal) —
            # this is what keeps the first u0 inside the pump/firmware gates — but
            # ONLY from FRESH telemetry. Stale/absent telemetry ⇒ defer: the next
            # _on_robot_state callback (inherently fresh) performs the seed.
            # NB: _seed_hold_from acquires _plan_lock itself — call it UNLOCKED.
            if not self._seeded:
                if not self._is_homed:
                    # A5 — no seeding before homing completes (the workspace gate
                    # would reject every attempt; see _on_robot_state).
                    self.get_logger().warning(
                        "streaming mode entered before homing completed — "
                        "seeding deferred until is_homed")
                elif self._robot_state_fresh():
                    self._seed_hold_from(self._latest_pos_rev)
                else:
                    self.get_logger().error(
                        "telemetry stale — waiting for fresh robot_state before "
                        "seeding")
            # NB "ENABLED" means "will emit once seeded" — the emitter itself is
            # gated on _streaming AND _seeded (a rejection above does not stop
            # this log; the 40 Hz frames start only after a successful seed).
            self.get_logger().debug(
                f"streaming ENABLED (mode {mode or 'none'})"
                + ("" if self._seeded else " — awaiting seed"))
        else:
            # Leaving the streaming set: stop publishing and require a fresh seed
            # on the next entry (the measured pose may have moved meanwhile).
            with self._plan_lock:
                self._current_mode = mode
                self._streaming = False
                self._seeded = False
                self._last_motor_rev = None
                self._last_hand_rev = None
                # Drop the torque stash too (audit 2026-07-16): without this, a
                # 5 Hz status tick landing in the re-entry window (reseeded but
                # before the first new frame) would republish the PREVIOUS
                # stream's last torque vector on leg_torques_diagnostic.
                self._last_torque_Nm = None
                self._escalation_stop = False
                self._escalate_stop_fail_count = 0
                self._pending_stop = False
            # FIX 1 — leaving the streaming set is a fresh context: drop the guard
            # freeze (nothing to hold now that the emitter is silent). If the guard
            # is still latched, the next _on_link_status re-computes should_freeze as
            # False (streaming is off) and re-arms cleanly on the next stream entry.
            self._guard_frozen = False
            self.get_logger().debug(f"streaming DISABLED (mode {mode or 'none'})")

    def _on_robot_state(self, msg) -> None:
        states = getattr(msg, 'motor_states', None)
        if not states or len(states) < _NUM_LEGS:
            return
        pos_rev = [float(states[i].pos_estimate) for i in range(_NUM_LEGS)]
        self._latest_pos_rev = pos_rev
        # The 7th entry is the HAND (teensy_bridge_node builds NUM_AXES = 7
        # MotorStateSingles). Guarded on length rather than assumed: this callback
        # already accepts a >= 6 message, and a six-axis publisher (an old bag
        # replay, a can_node-era recording) must leave the hand UNKNOWN rather than
        # index past the end and take the whole seed path down with an IndexError.
        if len(states) > _HAND_AXIS:
            self._latest_hand_rev = float(states[_HAND_AXIS].pos_estimate)
            self._latest_hand_vel_rps = float(states[_HAND_AXIS].vel_estimate)
        self._robot_state_mono = time.perf_counter()
        self._is_homed = bool(getattr(msg, 'is_homed', False))
        # Seed on the first telemetry after streaming is enabled — but never
        # before homing completes (A5): mid-homing extensions sit below the
        # workspace hard margin, so seeding can only fail (and at 100 Hz the
        # rejection spam buried the real fault on 2026-07-15).
        if self._streaming and not self._seeded and self._is_homed:
            self._seed_hold_from(pos_rev)

    def _robot_state_fresh(self) -> bool:
        """True iff a robot_state seed exists AND is within the staleness window."""
        return (self._latest_pos_rev is not None
                and (time.perf_counter() - self._robot_state_mono)
                <= self._robot_state_stale_s)

    def _seed_hold_from(self, pos_rev) -> bool:
        """Seed a hold at the measured pose (pos_estimate rev → ext → FK → gate).

        Returns True iff a hold was installed. The guard-recovery reseed (FIX 1/3)
        needs a definitive install signal, so every early-out returns False and the
        install path returns True; the other callers ignore the value (statement use).
        """
        # Defensive freshness gate: never seed from stale/absent telemetry — a
        # stale measured pose could place the first u0 outside the pump/firmware
        # gates. The _on_robot_state seed path is inherently fresh (mono stamped
        # immediately before the call), so this only guards a stray caller.
        if not self._robot_state_fresh():
            self.get_logger().error(
                "telemetry stale — waiting for fresh robot_state before seeding")
            return False
        ext_mm = np.asarray(pos_rev, dtype=float) / self._mm_to_rev
        try:
            pos, rot, _J = leg_lengths_to_pose(ext_mm, self._geom)
        except RuntimeError as e:
            self.get_logger().error(
                f"seed FK failed ({e}) — not streaming until a valid state")
            return False
        pose = np.concatenate([pos, rot_matrix_to_rotvec(rot)])
        # Route the seed through the canonical gate: build_hold validates the pose
        # (workspace + limits + finiteness) before install, so nothing — not even
        # the telemetry seed — bypasses feasibility.validate.
        try:
            plan = planner.build_hold(
                (pose, np.zeros(6), np.zeros(6)), self._limits, self._geom)
        except TrajectoryInfeasible as e:
            self._last_rejection = str(e)
            self.get_logger().error(
                f"seed hold rejected by gate ({e}) — not streaming until a valid "
                "state", throttle_duration_sec=1.0)
            return False
        now = time.perf_counter()
        with self._plan_lock:
            self._active_plan = plan
            self._plan_t0 = now
            self._seeded = True
            self._last_motor_rev = None
            self._last_hand_rev = None
            self._last_pose = pose
        # A fresh seed changes the commanded pose; the follower must not deadband
        # the first target against a stale one from a previous session.
        self._follower.reset()
        self._follower_target = None
        self._follower_input_lost = False
        self._pending_stop = False   # fresh at-rest seed supersedes any pending stop
        self._escalation_stop = False       # A3: a reseed clears the escalation latch
        self._escalate_stop_fail_count = 0
        self._catch_arrival_perf = None  # a fresh seed releases any frozen catch reach
        self.get_logger().info(
            f"stream live: holding at x={pose[0]:.1f} y={pose[1]:.1f} "
            f"z={pose[2]:.1f} mm (measured)")
        return True

    # ═══════════════════════════════════════════════════════════
    # Teensy guard-latch handling (FIX 1)
    # ═══════════════════════════════════════════════════════════

    @staticmethod
    def _kv_get(values, key: str, default: str = '') -> str:
        """Read a DiagnosticStatus KeyValue by key (the /link_status decode)."""
        for kv in values:
            if kv.key == key:
                return kv.value
        return default

    def _reseed_hold_at_measured(self) -> bool:
        """Instantly reseed a hold at the measured encoder pose (a ZERO-step reseed).

        Installs ``build_hold(measured)`` — an INSTANT collapse of the commanded u0
        onto the live encoder. This is safe ONLY when the command is already within
        the pump's per-frame step gate of measured: a >``max_step_rev`` u0 jump is
        REJECTED by the pump (it gates against the prior ACCEPTED frame), which
        deadlocks the stream — the 2026-07-10 flaw. So callers that cannot guarantee
        the command is already close (the latch edge, /recover's reseed) use
        ``_install_guard_descent`` instead, which walks u0 down THROUGH the gate. This
        instant reseed survives only on the guard-CLEAR edge, guarded by
        ``_command_within_step_of_measured``.

        Permitted in ALL streaming modes (an explicit recovery reseed, not a
        mode-entry seed). No-op (returns False) when not streaming or telemetry is
        stale. Does NOT touch ``_guard_frozen`` (the freeze is owned by
        ``_on_link_status``).
        """
        with self._plan_lock:
            streaming = self._streaming
        if not streaming:
            return False
        if self._latest_pos_rev is None or not self._robot_state_fresh():
            self.get_logger().error(
                "guard reseed skipped — no fresh robot_state to seed from")
            return False
        return self._seed_hold_from(self._latest_pos_rev)

    def _measured_pose(self):
        """FK of the live encoder → the 6-DOF pose the (frozen) legs are sitting at.

        Reads ``self._latest_pos_rev`` FRESH every call (never a cached snapshot): this
        is the descent's single re-sample point, and during a guard latch the leg keeps
        drifting ~0.1 rev as the ODrive closes its frozen lead offset (the 2026-07-11
        Event-1 −0.102 rev plateau). A descent onto a stale install-time pose would leave
        u0 off the drifted encoder → the bridge's convergence verify plateaus above tol.
        Re-sampling here is what lets each re-install (the bridge's bounded re-descend)
        chase the settling leg.

        Returns ``None`` when telemetry is absent/stale or the FK fails — the caller
        then freezes in place rather than descend toward an unknown target."""
        if self._latest_pos_rev is None or not self._robot_state_fresh():
            return None
        ext_mm = np.asarray(self._latest_pos_rev, dtype=float) / self._mm_to_rev
        try:
            pos, rot, _J = leg_lengths_to_pose(ext_mm, self._geom)
        except RuntimeError as e:
            self.get_logger().error(f"guard descent FK failed ({e})")
            return None
        return np.concatenate([pos, rot_matrix_to_rotvec(rot)])

    def _command_within_step_of_measured(self) -> bool:
        """True iff the current commanded u0 is within the pump step gate of measured.

        i.e. an instant ``build_hold(measured)`` reseed would NOT exceed the pump's
        per-frame step gate. Gates the guard-CLEAR-edge instant reseed: a converged
        descent (the /recover happy path, u0 within 0.25 rev of measured) reseeds a
        clean hold; a still-in-flight descent (a mid-descent bare /clear_errors, u0
        still up to the 1.0 rev guard band out) is left to finish rather than jump u0
        across the gate. Any sampling/FK error ⇒ treat as unsafe (do not reseed)."""
        if self._latest_pos_rev is None:
            return False
        try:
            cmd_rev = self._pose_to_motor_rev(self._current_state()[0])
        except Exception:  # noqa: BLE001 — a sampling/FK error ⇒ treat as unsafe
            return False
        meas = np.asarray(self._latest_pos_rev, dtype=float)
        return bool(np.max(np.abs(cmd_rev - meas)) <= self._limits.max_step_rev)

    def _freeze_in_place(self) -> None:
        """Stop the runaway by holding u0 at the last emitted pose (zero step).

        The last-ditch fallback when no collapsing descent can be built (stale
        telemetry, or a descent the gate rejects even after an in-place decel). u0
        stays diverged from the encoder, so /recover cannot converge and recovery
        needs the manual dance — but at least the command STOPS running away
        (``self._last_pose`` is the last already-gated frame we shipped)."""
        with self._plan_lock:
            self._active_plan = HoldPlan(self._last_pose)
            self._plan_t0 = time.perf_counter()
            self._last_motor_rev = None
            self._last_hand_rev = None

    def _build_descent_plan(self, seed, target):
        """Gate-validated profiled trajectory ``seed → target`` ending at rest.

        ``seed`` is the CURRENT COMMANDED ``(pose, twist, accel)`` (C2 continuation);
        ``target`` is the measured pose. Built with ``build_follow`` (the fast
        ``validate_follow`` gate), so EVERY emitted knot's u0 step stays under the
        gate's own knot-step bound (0.8·``max_step_rev``) — and thus under the pump's
        ``max_step_rev`` — unlike the >0.5 rev instant-reseed jump the pump rejected.

        Fallback for a gate-rejected direct descent (a near-boundary, outward-moving
        commanded seed whose rest-terminating overshoot leaves the workspace): decel
        IN PLACE first (``build_graceful_stop`` — minimal outward excursion) then a
        descent FROM REST → target, concatenated into one plan. The join is C2 (both
        halves are at rest at the stop's pose, so it is a zero-step, zero-velocity
        abut → every concatenated knot still passes the pump gate). Returns the plan,
        or ``None`` if every attempt is gate-rejected."""
        try:
            plan, _report = planner.build_follow(
                seed, target, self._limits, self._geom,
                self._limits.min_move_duration_s)
            return plan
        except TrajectoryInfeasible:
            pass
        # Direct descent rejected — decel in place, then descend from rest.
        try:
            stop = planner.build_graceful_stop(seed, self._limits, self._geom)
        except TrajectoryInfeasible:
            return None
        rest_pose = np.asarray(stop.final_pose, dtype=float)
        try:
            descent, _report = planner.build_follow(
                (rest_pose, np.zeros(6), np.zeros(6)), target,
                self._limits, self._geom, self._limits.min_move_duration_s)
        except TrajectoryInfeasible:
            return None
        return TrajectoryPlan(
            segments=tuple(stop.segments) + tuple(descent.segments),
            final_pose=descent.final_pose)

    def _install_guard_descent(self) -> bool:
        """Walk the commanded stream DOWN to the measured pose through the pump gate.

        Replaces the latch-edge instant reseed. The 2026-07-10 runaway left u0 ~0.5+
        rev past the frozen encoder; an instant ``build_hold(measured)`` there is a
        >``max_step_rev`` u0 jump the pump's 0.3 rev step gate REJECTS (it compares
        against the prior ACCEPTED frame), so the collapse never reached the Teensy
        and /recover could never converge. Instead we install a gate-validated
        PROFILED descent from the CURRENT COMMANDED state to the MEASURED pose (FK of
        the live encoder), ending at rest, at the CURRENT sitting limits — the emitter
        plays it out and u0 converges onto the encoder over ~0.5-3 s, each knot inside
        the pump gate, then it terminally holds at measured.

        The plant CANNOT move while this runs: a latched guard SUPPRESSES leg output
        on the Teensy, so this is a COMMAND-SPACE collapse only — it realigns u0 with
        the (stationary) encoder so a later CLEAR_ERRORS resumes output with u0
        already at the encoder (no MAX_DEVIATION re-trip).

        Used on the latch RISING edge AND by ``trajectory/reseed_from_measured``
        (/recover step 1) — idempotent: re-installing from the mid-descent commanded
        state just re-plans a fresh (shorter) descent to the same target.

        Returns True iff a collapsing descent was installed; False on the
        freeze-in-place fallback (stale telemetry, or a gate-rejected descent) — after
        which /recover cannot converge and the manual recovery dance is required.
        """
        with self._plan_lock:
            streaming = self._streaming and self._seeded
        if not streaming:
            return False
        target = self._measured_pose()
        if target is None:
            self.get_logger().error(
                "guard descent skipped — no fresh robot_state to descend toward; "
                "freezing u0 in place at the last emitted pose (recovery needs the "
                "manual dance)")
            self._freeze_in_place()
            return False
        plan = self._build_descent_plan(self._current_state(), target)
        if plan is None:
            self.get_logger().error(
                "guard descent gate-rejected (commanded seed near the envelope edge, "
                "even after an in-place decel) — freezing u0 in place at the last "
                "emitted pose; /recover cannot converge until the command clears")
            self._freeze_in_place()
            return False
        self._install(plan)
        self.get_logger().info(
            f"guard descent installed — easing the command down to the measured "
            f"pose (x={target[0]:.1f} y={target[1]:.1f} z={target[2]:.1f} mm) "
            f"over {plan.total_duration:.2f} s, then holding")
        return True

    def _on_link_status(self, msg) -> None:
        """Track the Teensy guard latch (FIX 1) off the bridge's /link_status.

        /link_status is a DiagnosticStatus the bridge publishes at 10 Hz; its
        ``fault_state`` KeyValue carries the guard reason (``NONE`` when healthy). A
        latched guard SUPPRESSES leg output on the Teensy while trajectory_node,
        blind, keeps advancing u0 — the 2026-07-10 runaway, where u0 ran 2.4-2.8 rev
        past the frozen encoder and every /clear_errors re-latched within one fault
        tick. On the RISING edge of a latch WHILE STREAMING we install a gate-validated
        PROFILED DESCENT that walks the commanded u0 DOWN onto the frozen encoder
        (each knot inside the pump step gate — an instant reseed there is a
        >max_step_rev jump the pump rejects) and FREEZE target advancement, so a later
        /clear_errors recovers with no re-trip; the emitter keeps streaming throughout
        (stopping it would trip SETPOINT_STALE at 250 ms), playing out the descent. On the
        CLEAR edge (fault back to NONE while still streaming) we reseed a hold at
        measured — but ONLY once the descent has collapsed u0 within the pump gate
        (the /recover happy path); a still-in-flight descent is left to finish.

        A latch OUTSIDE a streaming mode is a NO-OP for us: the emitter is not
        publishing, so there is nothing to freeze or reseed. This is also what keeps
        the benign prior-session SETPOINT_STALE latch at BOOT (streaming not yet enabled)
        from freezing anything — coherent with the arming pre-check, which is where
        that latch is meant to be caught.
        """
        fault = self._kv_get(msg.values, 'fault_state', 'NONE')
        latched = fault not in ('NONE', 'UNKNOWN', '')
        # The firmware's reason rides on every refusal (FW 48, BUG-123): an
        # Attempt ended by GUARD_LATCHED then says WHICH guard, e.g. HAND_STALL.
        self._guard_fault = fault
        # A5 (ARMING_CONTRACT) — mirror the wire's arming state so accepted
        # motion commands on a disarmed wire can be loud (this node otherwise
        # has no way to know its frames are being dropped: a disarmed bridge
        # holds no :5557 subscription, so the drop is invisible end-to-end).
        self._wire_armed = self._kv_get(msg.values, 'mpc_active', '0') == '1'
        # Unit C2 — lane latch / auto-recovery mirror (single writer: this callback).
        self._lane_latched = self._kv_get(
            msg.values, 'sched_hold_latched', '0').strip() == '1'
        self._lane_recovery = self._kv_get(
            msg.values, 'lane_recovery', 'idle').strip() or 'idle'
        self._lane_recovery_stage = self._kv_get(
            msg.values, 'lane_recovery_stage', '').strip()
        with self._plan_lock:
            streaming = self._streaming and self._seeded
        should_freeze = latched and streaming
        if should_freeze and not self._guard_frozen:
            # RISING edge — log ERROR once, then walk u0 DOWN onto the frozen encoder
            # via a gate-validated profiled descent (never an instant reseed: that was
            # a >max_step_rev jump the pump rejected — the 2026-07-10 deadlock).
            # _install_guard_descent freezes u0 in place (its own loud ERROR) if it
            # cannot build the descent (stale telemetry / gate-rejected).
            self._guard_frozen = True
            if fault == 'RECOVERING':
                # The bridge's host word (Hand jam or guard-recovery park on a
                # firmware reading NONE): not a firmware latch. Same freeze.
                self.get_logger().error(
                    "Host recovery in progress (fault_state=RECOVERING: Hand jam "
                    "or guard-recovery park, no firmware Guard latch) while "
                    "streaming — collapsing the command onto the measured "
                    "encoder via a profiled descent; target advancement "
                    "suspended until the recovery ends")
            else:
                self.get_logger().error(
                    f"Teensy guard LATCHED ({fault}) while streaming — collapsing the "
                    "command onto the measured encoder via a profiled descent; target "
                    "advancement suspended until CLEAR_ERRORS (recover with: ros2 "
                    "service call /recover std_srvs/srv/Trigger)")
            self._install_guard_descent()
        elif self._guard_frozen and not should_freeze:
            # CLEAR edge — drop the freeze. If the descent has CONVERGED (commanded u0
            # within the pump step gate of measured — the /recover happy path, which
            # clears only AFTER verifying convergence), an instant hold-at-measured
            # reseed is a clean zero-step refresh that also picks up any encoder drift.
            # If a descent is still IN FLIGHT (a mid-descent bare /clear_errors, u0
            # still up to the 1.0 rev guard band out), DON'T jump u0 across the pump
            # gate — leave the descent to finish (it terminally holds at measured); the
            # follower then resumes C2 from the current commanded state. If instead we
            # left the streaming set while latched, _on_control_mode already dropped
            # seed/freeze and there is nothing to reseed.
            self._guard_frozen = False
            if not latched and streaming:
                if self._command_within_step_of_measured():
                    self._reseed_hold_at_measured()
                self.get_logger().info(
                    "Teensy guard cleared — resuming target acceptance")

    def _svc_reseed_from_measured(self, request, response):
        """``trajectory/reseed_from_measured`` (Trigger, /recover step 1).

        Install (or re-install) the gate-validated PROFILED descent that walks the
        commanded u0 down onto the measured encoder — the same collapse the latch edge
        installs. The bridge's ``/recover`` calls this FIRST, then WAITS for the
        descent to converge before firing CLEAR_ERRORS, so the clear cannot re-trip
        MAX_DEVIATION. Installing an instant hold-at-measured here (the old behaviour)
        would JUMP u0 across the pump step gate mid-descent — the very deadlock this
        fix removes. Permitted in ALL streaming modes; does not touch ``_guard_frozen``
        (the guard is still latched here — the freeze releases only when /link_status
        reports ``fault_state=NONE``).
        """
        ok = self._install_guard_descent()
        response.success = bool(ok)
        response.message = (
            'installed a profiled descent onto measured'
            if ok else
            'descent unavailable — not streaming, telemetry stale, or gate-rejected '
            '(froze in place; see node log)')
        return response

    @property
    def _lane_frozen(self) -> bool:
        """True while the streamed lane is latched or the bridge is recovering it."""
        return self._lane_latched or self._lane_recovery == 'in_progress'

    def _lane_frozen_msg(self) -> str:
        """Refusal text for an advancing command during a lane latch ('' if none)."""
        if self._lane_recovery == 'in_progress':
            return ("refused: lane recovery in progress (stage "
                    f"{self._lane_recovery_stage or '?'})")
        if self._lane_latched:
            return ("refused: the firmware is holding a latched streamed lane — "
                    "auto-recovery pending; if lane_recovery=failed, DEACTIVATE "
                    "then ACTIVATE (IDLE then TRAJECTORY in the GUI)")
        return ''

    def _guard_frozen_msg(self) -> str:
        """Uniform reject text for an advancing command refused during a guard latch."""
        fault = getattr(self, '_guard_fault', '') or ''
        why = f' [fault_state={fault}]' if fault not in ('', 'NONE', 'UNKNOWN') else ''
        if fault == 'RECOVERING':
            return ("host recovery in progress (fault_state=RECOVERING: Hand jam "
                    "or guard-recovery park, no firmware Guard latch) — command "
                    "advancement is frozen at the measured hold until it ends; "
                    "wait, or /recover (or /clear_errors) if it does not end")
        return (f"Teensy guard latched (E-STOP){why} — command advancement is frozen at "
                "the measured hold; recover with /recover (or /clear_errors) before "
                "commanding motion")

    # ═══════════════════════════════════════════════════════════
    # SpaceMouse / GUI follower (Phase 3)
    # ═══════════════════════════════════════════════════════════

    def _on_platform_pose(self, msg) -> None:
        """Store the latest streaming target (SPACEMOUSE/GUI).

        Gated exactly like ``mpc_bridge_node._on_platform_pose``: only when the
        current mode is a follower (pose-accepting) mode AND the message's
        ``publisher`` field matches the active mode. The gravity-levelling
        correction is composed into the target orientation here (verbatim port), so
        the emitter thread reads a fully-corrected target. Only the newest target is
        retained (drain-to-latest); the emitter drains it each tick.
        """
        if self._current_mode not in _FOLLOWER_MODES:
            return
        if str(msg.publisher).upper() != self._current_mode:
            return
        # FIX 1 — a latched guard freezes command advancement; drop fresh SpaceMouse
        # targets (WARN throttled) so u0 does not chase them onto suppressed legs.
        if self._lane_frozen:
            self.get_logger().warning(
                "streamed lane latched / recovering — ignoring SpaceMouse target "
                "(holding)", throttle_duration_sec=1.0)
            return
        if self._guard_frozen:
            if getattr(self, '_guard_fault', '') == 'RECOVERING':
                self.get_logger().warning(
                    "host recovery in progress (RECOVERING, no firmware Guard "
                    "latch) — ignoring SpaceMouse target (holding at measured)",
                    throttle_duration_sec=1.0)
                return
            self.get_logger().warning(
                "Teensy guard latched — ignoring SpaceMouse target (holding at "
                "measured); recover with /recover or /clear_errors",
                throttle_duration_sec=1.0)
            return
        p = msg.pose_stamped.pose.position
        q = msg.pose_stamped.pose.orientation
        rot = quat_to_rot_matrix(float(q.w), float(q.x), float(q.y), float(q.z))
        rotvec = rot_matrix_to_rotvec(rot)
        # C-LEVEL-1 ingest E1: a wire target is EXTERNAL, so the levelling
        # correction is applied here, exactly once, before the pose reaches the
        # follower. The emitter thread therefore reads a fully-corrected target.
        # C-LEVEL-2: the correction is built FOR THIS POSE — the map residual is
        # read at the UNCORRECTED intent x/y, once, here.
        intent = np.array([float(p.x), float(p.y), float(p.z),
                           rotvec[0], rotvec[1], rotvec[2]])
        try:
            correction = levelling.correction_for_pose(
                self._gravity_offset, self._active_tilt_map(), intent)
        except tilt_map.TiltMapError as exc:
            correction = self._tilt_map_degraded('E1 platform_pose', exc)
        target = levelling.correct_pose(intent, correction)
        # Atomic single-reference publish (pose, timestamp) — no lock needed; the
        # emitter reads whichever tuple is current.
        self._follower_target = (target, time.perf_counter())

    def _on_gravity_offset(self, msg) -> None:
        """Store the gravity-levelling correction (C-LEVEL-1's stored ``R``).

        The orchestrator publishes ``[tilt_x, tilt_y]`` (rad) — the measured tilt
        error; the sign convention that turns it into the counter-tilting
        correction lives in ``motion/levelling.py``, shared with mpc_bridge_node.
        The RAW reading is stashed in ``self._gravity_offset_raw`` (used only to
        re-derive the effective offset if ``level_trim_deg`` changes later);
        ``self._gravity_offset`` — what every ingest site actually reads — is
        this raw reading plus the currently-active trim
        (``_apply_level_trim_param``), same point, same convention.

        The correction can change mid-session (the operator levels *after*
        launch). By C-LEVEL-1's in-flight rule an already-installed plan keeps the
        frame it was built in — nothing re-reads this value for a live plan — and
        the next plan install picks the new one up. Re-framing a live plan would
        step the commanded pose on the wire (2.77 mm on one 25 ms knot for the
        2026-07-25 offset, which the pump's 0.3 rev gate would not catch).

        A malformed message is dropped WITHOUT setting the loaded flag: the
        flag's whole job is to answer "does this process know where level is?",
        and a message it could not decode did not tell it. Malformed means
        either FEWER THAN TWO VALUES or a NON-FINITE value — NaN/inf would
        otherwise be negated into ``correction_from_offset`` (which does no
        finiteness validation of its own), poisoning every later target with a
        NaN rotation that only surfaces downstream as a feasibility rejection
        AFTER the toss has claimed the platform. Refusing here keeps the loud
        failure where the contract wants it: before the throw, as
        ``REJECTED_NOT_LEVELLED``.
        """
        if len(msg.data) < 2:
            return
        tilt_x, tilt_y = float(msg.data[0]), float(msg.data[1])
        if not (math.isfinite(tilt_x) and math.isfinite(tilt_y)):
            self.get_logger().error(
                f"gravity correction IGNORED — non-finite offset "
                f"[{tilt_x}, {tilt_y}]; this node still holds no correction")
            return
        # C-LEVEL-2 keeps this validation and this flag EXACTLY as they were —
        # the map changes what number the correction is built from, never
        # whether a correction is loaded. The raw offset is stored alongside the
        # matrix because the ingest sites compose `offset + map residual` before
        # the single Rodrigues; the matrix stays the offset-only answer.
        self._gravity_offset_raw = (tilt_x, tilt_y)
        eff_x, eff_y = levelling.offset_with_trim(
            tilt_x, tilt_y, *self._level_trim_deg)
        self._gravity_offset = (eff_x, eff_y)
        self._gravity_correction = levelling.correction_from_offset(
            eff_x, eff_y)
        self._gravity_correction_loaded = True
        if self._level_trim_deg == (0.0, 0.0):
            self.get_logger().info(
                f"level correction updated: tilt x={tilt_x:.4f} "
                f"y={tilt_y:.4f} rad")
        else:
            self.get_logger().info(
                f"level correction updated: tilt x={tilt_x:.4f} "
                f"y={tilt_y:.4f} rad + level_trim_deg "
                f"[{self._level_trim_deg[0]:+.3f}, "
                f"{self._level_trim_deg[1]:+.3f}] deg -> effective "
                f"x={eff_x:.4f} y={eff_y:.4f} rad")

    def _apply_level_trim_param(self, value) -> None:
        """Validate ``value`` as ``level_trim_deg`` and (re)derive the
        effective ``self._gravity_offset`` from the stashed raw reading
        (``self._gravity_offset_raw``) plus it.

        Called at startup, with the declared parameter's initial value (which
        is how a trim of ``[0.0, 0.0]`` ends up baked into the very first
        ``self._gravity_offset`` assignment — see ``__init__``), and from
        ``_on_set_parameters`` on every live ``level_trim_deg`` set. All
        arithmetic/validation is ``motion/levelling.validate_trim_deg`` /
        ``offset_with_trim`` — this method only logs and updates state, per
        the same "node stays thin" rule the rest of the levelling frame
        follows (``motion/levelling.py`` module docstring).

        An out-of-range or malformed trim is REFUSED (WARN) and ``(0.0,
        0.0)`` is used in its place — never the previous trim. There is no
        "last-good value" to fall back to that is any safer than 0, and
        pretending the refused value had silently become the old one would
        be the more surprising behaviour of the two.
        """
        ok, trim_x, trim_y, reason = levelling.validate_trim_deg(value)
        if not ok:
            self.get_logger().warning(
                'level_trim_deg %r REFUSED (%s); using [0.0, 0.0]'
                % (value, reason))
            trim_x, trim_y = 0.0, 0.0
        changed = (trim_x, trim_y) != self._level_trim_deg
        self._level_trim_deg = (trim_x, trim_y)
        eff_x, eff_y = levelling.offset_with_trim(
            self._gravity_offset_raw[0], self._gravity_offset_raw[1],
            trim_x, trim_y)
        self._gravity_offset = (eff_x, eff_y)
        self._gravity_correction = levelling.correction_from_offset(
            eff_x, eff_y)
        if changed or not self._level_trim_logged:
            self.get_logger().info(
                'level_trim_deg = [%+.4f, %+.4f] deg (added to the raw '
                '/gravity_offset reading before the correction is built; '
                'effective offset x=%.6f y=%.6f rad)'
                % (trim_x, trim_y, eff_x, eff_y))
            self._level_trim_logged = True

    # ── C-LEVEL-2: tilt-map load / reload / degrade ─────────────

    def _load_tilt_map(self) -> tuple[bool, str]:
        """Resolve and load ``config/tilt_calibration.yaml``. Returns (ok, message).

        **Never raises** — it runs in ``__init__`` and in a service callback, and
        C-LEVEL-2 is non-gating: no state of the calibration file may stop the
        node coming up or take down a callback.

        Three outcomes, and the middle one is the design decision worth reading:

        * **Loaded** — every validation in ``tilt_map.parse_tilt_map`` passed.
          The map, its version and its path are swapped in as single reference
          assignments (the ``_on_gravity_offset`` pattern: values first, the
          observable flag last) and ``ok`` is True.
        * **No file** — *the map is UNLOADED and ``ok`` is True.* Reload's
          contract is "make this node's map agree with the file", and absence is
          a legitimate, non-gating state (C-LEVEL-2: absence silent, invalidity
          loud). It is also load-bearing for the Phase-3 acquisition tool, whose
          ``--force-uninstall`` moves the file aside and reloads precisely to
          reach ``tilt_map_loaded == false`` before a capture — a capture run
          with a map loaded bakes the map into its own successor. Keeping a
          stale in-memory map after the operator deliberately removed the file
          would defeat that, silently, in the one workflow that most needs it.
          Dropping a live map is logged at WARN; never having had one, at INFO.
        * **Invalid** — the previous map is **kept**, ``tilt_map_loaded`` is
          unchanged, ``ok`` is False and the reason is logged at ERROR. All or
          nothing: there is no partial load and no per-node repair, because a
          half-trusted map is indistinguishable at the machine from a correct
          one until a ball misses.
        """
        candidates = tilt_map.tilt_map_candidates()
        path = tilt_map.resolve_tilt_map_path()

        if path is None:
            had_map = self._tilt_map is not None
            previous = self._tilt_map_version
            self._tilt_map = None
            self._tilt_map_version = ''
            self._tilt_map_path = ''
            self._tilt_map_degrade_logged = False
            self._tilt_map_dormant_logged = False
            self._tilt_map_loaded = False
            # `candidates` can hold one, two or three paths (the source tree is
            # absent for a deployment outside the repo, the ament share dir for
            # an unsourced overlay), so never index it — and say so plainly if
            # it is empty rather than logging a dangling "tried: ".
            message = ("no tilt calibration map found (tried: "
                       + ('; '.join(candidates) if candidates
                          else '<no candidate paths — set $'
                               + tilt_map.TILT_MAP_ENV + '>')
                       + ") — commanded poses use the single gravity offset "
                         "only (C-LEVEL-1)")
            # A SET-but-missing $JUGGLEBOT_TILT_CAL is not plain absence: the
            # operator asked for a specific calibration and is getting none.
            # The override is authoritative (it is the ONLY candidate), so a
            # typo silently degrades the whole session to C-LEVEL-1 while the
            # operator believes a map is applied — INFO buries that at the
            # default log level, which is the failure this WARN exists for.
            # Plain absence (no env var) stays INFO: it is the state every
            # uncalibrated machine is in and must cost nothing.
            override = os.environ.get(tilt_map.TILT_MAP_ENV)
            if had_map:
                message = (f"tilt calibration file is gone — map {previous} "
                           f"UNLOADED. " + message)
                self.get_logger().warning(message)
            elif override:
                message = (f"${tilt_map.TILT_MAP_ENV} is set to {override!r} "
                           f"but NO FILE EXISTS there — the override is "
                           f"authoritative, so nothing else was tried and this "
                           f"session runs UNCALIBRATED. Fix the path or unset "
                           f"the variable. " + message)
                self.get_logger().warning(message)
            else:
                self.get_logger().info(
                    "tilt map: none found — single gravity offset only")
                self.get_logger().debug(message)
            return True, message

        try:
            loaded = tilt_map.load_tilt_map(path)
        except tilt_map.TiltMapError as exc:
            kept = self._tilt_map_version if self._tilt_map is not None else 'none'
            message = (f"tilt calibration REJECTED (nothing loaded from this "
                       f"file): {exc} — still applying map [{kept}]")
            self.get_logger().error(message)
            return False, message
        except Exception as exc:
            # load_tilt_map's contract is that every failure is a TiltMapError,
            # so this is a defect rather than a bad file — but it arrives on a
            # callback (or in __init__) where raising would take the node down
            # over a *refinement*. Report it as a rejection and keep running.
            kept = self._tilt_map_version if self._tilt_map is not None else 'none'
            message = (f"tilt calibration loader FAILED unexpectedly on {path}: "
                       f"{type(exc).__name__}: {exc} — still applying map "
                       f"[{kept}]")
            self.get_logger().error(message)
            return False, message

        n_y, n_x = loaded.shape
        self._tilt_map = loaded
        self._tilt_map_version = str(loaded.version)
        self._tilt_map_path = str(path)
        self._tilt_map_degrade_logged = False
        self._tilt_map_dormant_logged = False
        self._tilt_map_loaded = True
        message = (f"tilt calibration loaded: version={loaded.version} "
                   f"grid={n_x}x{n_y} z_mm={loaded.z_mm} from {path}")
        self.get_logger().info(
            f"tilt map loaded: {loaded.version}, grid {n_x}x{n_y}")
        self.get_logger().debug(message)
        # `z_mm` is provenance — deliberately EXCLUDED from the version hash and
        # never keyed on by the lookup — so a map captured at one height applies
        # silently at every other. The residual field is pose-dependent in three
        # dimensions, not two: a grid captured at z=200 describes a plane the
        # session at z=170 is not on, and nothing downstream can tell. The
        # version string cannot carry this (by design), so the load is the only
        # place an operator can be told. WARN, never refuse: C-LEVEL-2 is
        # non-gating, and an off-plane map is a precision question, not a safety
        # one.
        if loaded.z_mm is not None:
            standard_z = float(hw.JB_OP_DEFAULT_ACTIVE_Z_MM)
            if abs(float(loaded.z_mm) - standard_z) > _TILT_MAP_Z_TOL_MM:
                self.get_logger().warning(
                    f"tilt map [{loaded.version}] was captured at "
                    f"z_mm={float(loaded.z_mm):.1f} but the standard active "
                    f"plane is {standard_z:.1f} mm — the residual grid is "
                    f"applied at EVERY height regardless (z is provenance, not "
                    f"a lookup key), so this calibration is being used off the "
                    f"plane it was measured on. Recapture at "
                    f"{standard_z:.1f} mm, or accept the extrapolation "
                    f"knowingly.")
        return True, message

    def _active_tilt_map(self):
        """The map the ingest sites may apply — ``None`` until the node is level.

        **The map is gated on the level reference, not on its own loadedness.**
        The stored residual is reference-free at capture (home-referenced,
        2026-08-10: ``M(P) = f(P) − f(home)``), but *applying* it composes a
        rotation onto the live correction ``C_now`` (C-LEVEL-2 § "The map is
        gated on the level reference"). Before the first ``/gravity_offset``
        arrives, ``_gravity_offset`` is the ``(0.0, 0.0)`` placeholder — "we
        do not know the tilt", not "the tilt is zero" — so composing the
        residual onto it would command a rotation referenced to nothing. That
        state is reachable at **every boot** once
        ``config/tilt_calibration.yaml`` is committed, because the map loads in
        ``__init__`` and the offset arrives only when the operator runs `level`.

        Returning ``None`` makes those poses behave **exactly** as C-LEVEL-1
        unlevelled — identity — which is what the machine did before this phase
        existed, and what the rest of the stack (the toss's
        ``REJECTED_NOT_LEVELLED`` gate) already assumes an unlevelled node does.
        The map stays loaded and observable (``tilt_map_loaded`` is true, the
        version is published): it is DORMANT, not unloaded, and it starts
        applying the moment the offset lands with no reload needed.
        """
        if not self._gravity_correction_loaded:
            if self._tilt_map is not None and not self._tilt_map_dormant_logged:
                self._tilt_map_dormant_logged = True
                self.get_logger().warning(
                    f"tilt map [{self._tilt_map_version}] is loaded but DORMANT "
                    f"— not levelled yet, so poses use the identity "
                    f"correction until `level` runs (the map then applies "
                    f"with no reload)")
            return None
        return self._tilt_map

    def _svc_reload_tilt_map(self, request, response):
        """``trajectory/reload_tilt_map`` (``std_srvs/Trigger``).

        ``std_srvs/Trigger`` deliberately, so adding this service needs no
        ``jugglebot_interfaces`` rebuild — the observability *fields* already
        force one, and a second forced rebuild buys nothing.

        The Phase-3 acquisition tool calls this after writing the map file, so
        the response message carries the loaded ``tilt_map_version`` (and the
        grid shape) for the tool's readback. C-LEVEL-2's in-flight rule is
        inherited for free and is NOT re-stated in code: the correction is baked
        into a plan's endpoint at build time and nothing re-reads it, so a reload
        during an executing plan cannot re-frame it — the next install picks the
        new map up.
        """
        ok, message = self._load_tilt_map()
        response.success = bool(ok)
        response.message = message
        return response

    def _tilt_map_degraded(self, where: str, exc) -> np.ndarray:
        """A map lookup raised at ingest — degrade this pose to offset-only.

        Returns the stored C-LEVEL-1 correction, which is exactly what the
        machine would command with no map at all. ``tilt_map.lookup`` raises on
        a **non-finite query**, i.e. an intent pose whose x or y is NaN/inf —
        an upstream defect that the map refuses to launder into the commanded
        rotation. Before C-LEVEL-2 such a pose flowed through the correction
        untouched (it rewrites rotation only) and was rejected downstream by
        ``feasibility.validate``; degrading here preserves that exactly, instead
        of converting a downstream rejection into a dead callback.

        WARN once per loaded map, not per pose: the fault is a property of the
        client, so a NaN-emitting one would otherwise log at the full ingest
        rate and bury everything else (the 4091-ERROR-lines-in-41 s failure mode
        the seed gate already exists to prevent).

        Each ingest site keeps its own ``try``/``except`` around
        ``levelling.correction_for_pose`` rather than delegating the whole build
        to a helper here, deliberately: ``tests/ros/test_levelling_frame.py``'s
        structural manifest keys on (scope, dotted callee), so a per-site call is
        what makes *dropping the map at one of the six ingests* a manifest
        failure. Only the policy — which correction to fall back to, and how
        loudly — is centralised.
        """
        if not self._tilt_map_degrade_logged:
            self._tilt_map_degrade_logged = True
            self.get_logger().warning(
                f"tilt map lookup failed at {where}: {exc} — this pose uses the "
                f"gravity offset only (C-LEVEL-1). Further failures against map "
                f"[{self._tilt_map_version}] are silent.")
        return self._gravity_correction

    def _corrected_neutral_pose(self) -> np.ndarray:
        """The neutral active pose as a TARGET, in the levelled frame (C-LEVEL-1).

        The neutral constant is external (it is built into the node), so it is
        corrected — but **at use, never at construction**. ``_neutral_pose`` is a
        stored array read from five places; correcting the stored value would
        double-apply the moment a new ``/gravity_offset`` arrived, and the offset
        *does* arrive mid-session.

        Only the two reads that are genuine planner TARGETS come through here
        (``go_home`` = E5, and ``timed_target(hold_after=False)``'s return target
        = E6). The other three reads are a pre-seed ``_current_state()`` fallback,
        the ``_last_pose`` initialiser — both **seeds**, which C-LEVEL-1 forbids
        correcting — and a response-string format that reads the *position*
        component. None of them may use this.

        C-LEVEL-2: the map is keyed on the neutral constant's own ``(x, y)``
        (0, 0 — the home node, where the residual is ≈ 0 by construction), not
        on wherever the platform currently is. The neutral IS the target here.
        """
        try:
            correction = levelling.correction_for_pose(
                self._gravity_offset, self._active_tilt_map(), self._neutral_pose)
        except tilt_map.TiltMapError as exc:
            correction = self._tilt_map_degraded('E5/E6 neutral', exc)
        return levelling.correct_pose(self._neutral_pose, correction)

    def _follower_tick(self, now: float) -> bool:
        """One follower replan for wall time ``now``. Returns True iff a new plan
        was installed (so the caller re-reads the active plan). Runs on the emitter
        thread; must never raise (caller contains exceptions defensively too).

        Fresh target → track it (``follower.follow`` → install on accept, keep the
        last valid plan + throttled WARN on a gate rejection or a saturation clamp).
        No fresh target within the input-loss window → install a graceful stop ONCE
        (decel-to-rest in place), so a dead SpaceMouse node leaves the platform
        stopped, not drifting on a stale plan. A None target within the grace window
        since follower-mode entry is NOT input loss — it is the pre-first-frame
        window before any SpaceMouse frame arrives.
        """
        target_tuple = self._follower_target
        fresh = (target_tuple is not None
                 and (now - target_tuple[1]) <= self._follower_input_loss_s)

        if fresh:
            self._follower_input_lost = False
            # A fresh target supersedes any pending stop — UNLESS the escalation latch
            # is set (A3): during an escalation episode the seed is corrupt/wedged, so
            # a fresh 100 Hz stick must NOT keep cancelling the stop. The latch clears
            # only when a fresh plan actually installs (below) — i.e. the follower has
            # recovered — or on a reseed / mode change.
            if not self._escalation_stop:
                self._pending_stop = False
            # Capture the seed-sample time BEFORE sampling, then install the follow
            # plan with t0 = seed_mono so the plan's time origin matches the state it
            # was seeded from (no v·Δt rewind at every replan — the per-replan-t0-skew
            # finding).
            seed_mono = time.perf_counter()
            result = self._follower.follow(
                self._current_state(), target_tuple[0], self._limits)
            self._last_alpha = float(result.alpha)
            if result.saturated:
                self.get_logger().warning(
                    "follower target outside workspace — clamped to nearest "
                    "reachable pose", throttle_duration_sec=1.0)
            if result.rejection:
                self._last_rejection = result.rejection
                self.get_logger().warning(
                    f"follower target rejected ({result.rejection}) — holding "
                    "last valid plan", throttle_duration_sec=1.0)
            if result.escalate:
                # Sustained chase rejects (A3): the seed is corrupt or wedged near a
                # boundary. Latch a graceful stop off this flag; the pending-stop
                # retry (post-publish) drives it, with the HoldPlan backstop if it
                # never converges. Level-triggered — deduped by the latch.
                self._enter_escalation_stop(result.rejection)
            if result.plan is not None:
                # Conditional install (TOCTOU guard): re-check under _plan_lock that
                # the mode is still a follower mode. A concurrent mode-exit may have
                # installed a graceful stop during this tick's ~4-7 ms gate — dropping
                # this stale follow plan lets that stop survive.
                installed = self._install(
                    result.plan, t0=seed_mono, require_follower_mode=True)
                if installed:
                    # A fresh plan accepted + installed: the follower has recovered
                    # (a chase that tracks, or an A2 graceful stop) — the escalation
                    # episode is over (A3: this is what clears the latch).
                    self._clear_escalation_stop()
                    # A fresh tracking plan supersedes any pending stop. During an
                    # escalation episode the fresh-target clear above (line ~853) is
                    # gated off _escalation_stop, so it is SKIPPED on the recovery
                    # tick; without this, _pending_stop leaks True and the next tick's
                    # retry installs a spurious stop over the just-recovered plan. The
                    # install succeeded with require_follower_mode=True, so we are
                    # provably still in follower mode (not a mode-exit stop to keep).
                    self._pending_stop = False
                    if result.report is not None:
                        self._last_peak_vel_mmps = result.report.peak_leg_vel_mmps
                        self._last_peak_acc_mmps2 = result.report.peak_leg_acc_mmps2
                        self._last_peak_jerk_mmps3 = result.report.peak_leg_jerk_mmps3
                return installed
            return False

        # Not fresh. A None target within the input-loss window SINCE FOLLOWER-MODE
        # ENTRY is the pre-first-frame grace period (no SpaceMouse frame yet), NOT
        # input loss — keep the seeded hold and wait. Only past that window (or with
        # a genuinely stale target) do we declare loss.
        if target_tuple is None:
            entry = self._follower_entry_mono
            if entry is None or (now - entry) <= self._follower_input_loss_s:
                return False

        # Input loss: stop once. A SUCCESSFUL stop latches _follower_input_lost so we
        # don't re-stop every tick (a fresh target un-latches it above); a FAILED
        # build defers to the pending-stop retry in _emit_once (does NOT latch
        # failure — retry from the decaying live state until it converges).
        if not self._follower_input_lost and not self._pending_stop:
            try:
                # Seeded and installed at the wire horizon (I-INSTALL-1, P3).
                self._install_stop_at_wire_horizon(
                    lambda seed: planner.build_graceful_stop(
                        seed, self._limits, self._geom,
                        max_iters=_STOP_RETRY_ITERS))
            except TrajectoryInfeasible as e:
                self._request_pending_stop(str(e))
                return False
            self._follower_input_lost = True
            self.get_logger().warning(
                "follower input loss — installed a graceful stop",
                throttle_duration_sec=1.0)
            return True
        return False

    def _request_pending_stop(self, reason: str) -> None:
        """Flag that a graceful stop is wanted but build_graceful_stop rejects the
        current seed (near-boundary outward-moving: decel overshoot > boundary
        margin). ``_emit_once`` retries it every tick from the decaying live state
        until it converges — a few ticks — instead of latching failure. Loud ERROR
        once (on the transition into the pending state), NOT per tick."""
        self._last_rejection = reason
        if not self._pending_stop:
            self.get_logger().error(
                f"graceful stop deferred — near-boundary outward seed ({reason}); "
                "retrying from the decaying live state until it converges")
        self._pending_stop = True

    def _enter_escalation_stop(self, reason: str) -> None:
        """Latch a follower-escalation stop (A3).

        The follower has reported ``escalate=True`` — ``CHASE_ESCALATE_TICKS``
        consecutive chase rejects, meaning the seed is corrupt or wedged near a
        boundary (a fresh target the chase can never make feasible). Drive the
        pending-stop machinery so the post-publish retry installs a graceful stop
        (with the HoldPlan backstop if it never converges). Log ERROR ONCE per
        episode (deduped by the latch), with the seed's leg extensions so the
        forensic trail names the wedged pose."""
        # Latch under _plan_lock and re-check the mode: a concurrent _on_control_mode
        # may have left the follower mode (clearing these latches atomically with its
        # own _current_mode write) DURING this tick's in-flight follow(). Latching
        # after that exit would leak _escalation_stop into the new mode — the TOCTOU
        # install guard drops the stale follow plan, so _clear_escalation_stop never
        # runs to undo it. If we have already left, refuse: the mode-exit's own stop
        # logic owns the stop now.
        with self._plan_lock:
            if self._current_mode not in _FOLLOWER_MODES:
                return
            self._pending_stop = True
            first_escalation = not self._escalation_stop
            if first_escalation:
                self._escalation_stop = True
                self._escalate_stop_fail_count = 0
        if not first_escalation:
            return
        # Log ERROR once per episode (deduped by the latch) OUTSIDE the lock —
        # _current_state acquires _plan_lock itself.
        try:
            seed_pose = self._current_state()[0]
            ext = pose_to_leg_lengths(
                np.asarray(seed_pose[:3], dtype=float),
                rotvec_to_rot_matrix(np.asarray(seed_pose[3:6], dtype=float)),
                self._geom)
            ext_s = np.array2string(ext, precision=1)
        except Exception:  # noqa: BLE001 — the log must never raise
            ext_s = 'n/a'
        self.get_logger().error(
            f"follower escalation — {self._follower.consecutive_rejects} "
            f"consecutive chase rejects ({reason}); seed leg ext {ext_s} mm — "
            "requesting a graceful stop (corrupt / boundary-wedged seed)")

    def _clear_escalation_stop(self) -> None:
        """Clear the escalation latch (A3): the follower recovered (a fresh plan
        accepted + installed), or the seed was reseeded / the mode left."""
        self._escalation_stop = False
        self._escalate_stop_fail_count = 0

    # ═══════════════════════════════════════════════════════════
    # Services (Trigger)
    # ═══════════════════════════════════════════════════════════

    def _snap_t0_to_grid(self, t: float) -> float:
        """Round a plan-time origin UP onto the emitter's absolute knot grid
        (C2FF spec, 2026-09-14) — the first UN-EMITTED knot at/after ``t``.

        Uses :func:`_ceil_to_grid` at ``self._limits.knot_dt_s`` (== the
        emitter's own ``dt``; both come from the same
        ``hw.JB_TRAJ_KNOT_DT_S``), i.e. the SAME fixed G=0 grid
        ``_emitter_loop`` ticks on — no cross-thread state to share, it is a
        pure function of ``dt`` and the instant.

        Only the CyclePlan-carrying (hand-track) install paths call this — see
        ``_svc_install_segment``'s fresh-origin branch. Every other install
        (holds, go_to_pose, the follower, guard descents — and, before the R4
        FSM deletion (2026-09-24), the retired ``trajectory/plan_cycle`` path)
        keeps its un-snapped ``t0`` unchanged: the C2 gate this exists for is a
        HAND fact, and snapping every install would ripple into timing paths
        this spec never touched.
        """
        return _ceil_to_grid(float(t), float(self._limits.knot_dt_s))

    def _current_state(self, *, at_mono=None):
        """Sample the active plan at ``now`` → ``(pose, twist, accel)`` seed.

        ``at_mono`` overrides the sample instant with a ``perf_counter()`` value
        the CALLER captured. Every existing call site leaves it None and reads
        "now", which is what a guard comparing against the live machine wants.
        The one caller that passes it is :meth:`_cycle_start_state`, which has to
        sample the pose, the hand and the running cup track at ONE instant: a
        seed whose channels are read at three different ``perf_counter()`` calls
        describes no machine at any of them, and the cup ACCELERATION it now
        samples moves at the plan's own jerk — up to the session's 150 000 mm/s³
        cap, so a millisecond of scheduling skew is worth as much as 150 mm/s² of
        boundary-condition error, five times the 27.9 mm/s² a live carry was
        measured carrying.

        ``plan.state_at(now - t0)`` is UNCHANGED by the C2FF spec's emitter
        lead ``L`` (2026-09-14): ``L`` only decides which knot the EMITTER
        publishes ahead of a given tick, never the plan's own physical time
        origin. Under the scheduled-clock firmware design the wire plays each
        knot AT its stamped ``t_origin_us`` rather than at UDP arrival, so the
        command the machine is actually running at real wall-clock ``now`` is
        — more faithfully than under the old arrival-timed transport — exactly
        ``plan.state_at(now - t0)``. Nothing here needed to change; this note
        is the "why not" a future reader would otherwise have to re-derive.
        """
        with self._plan_lock:
            plan, t0 = self._stream_plan_locked()
        if plan is None or t0 is None:
            return (self._neutral_pose.copy(), np.zeros(6), np.zeros(6))
        now = time.perf_counter() if at_mono is None else float(at_mono)
        return plan.state_at(now - t0)

    def _stream_plan_locked(self):
        """``(plan, t0)`` the WIRE plays -- caller holds ``_plan_lock``.

        I-INSTALL-1 (``motion/skills/INVARIANTS.md``), its one enforcement
        point: a fresh-origin install never pre-empts the running record before
        its origin. While ``_install`` has left a :class:`StreamHandoff` bound
        to the CURRENT head this returns it (the running record until the
        head's ``t0``, the head from it); otherwise the head itself. Readers:
        the emitter (``_emit_once``), ``_current_state`` and
        ``_commanded_hand_state`` -- i.e. everything that asks "what is the
        machine being commanded to" (graceful stops, holds, guard descents, the
        install-continuity guard and every live seed). Everything that PLANS
        reads ``_active_plan`` / ``_cycle`` instead (the next splice, re-aims,
        ``_refusal_timing``, ``/trajectory/status``). The identity bind means a
        direct ``_active_plan`` assignment (backstop freeze, escalation hold)
        retires the handoff with no extra write.
        """
        h = self._handoff
        if h is not None and h.head is self._active_plan:
            return h, self._plan_t0
        return self._active_plan, self._plan_t0

    def _wire_horizon(self):
        """``(t_next, h)``: the first emitter tick that has NOT yet sampled
        the stream and the COMMITTED horizon ``h = t_next + (WIRE_READ_KNOTS -
        2)*dt`` (I-WIRE-8; owner decision 2026-11-29), or None when no tick has
        sampled yet. The first unsampled stamp is ``t_next + EMIT_LEAD_KNOTS*dt``;
        ``h`` is ``COMMITTED_KNOTS - 2`` knots after it, the last committed
        Knot of the last published frame, so a stop seeded at ``h`` changes no
        committed Knot (the firmware accepts a late successor there
        unconditionally).

        Every frame stamped before ``h`` has already been built from the
        running record (or is built from it by an overdue tick through the
        StreamHandoff), so ``h`` is the earliest instant any install can take
        the wire without rewriting a committed Knot. ``t_next`` is the tick after the last claim
        (``_emit_claimed_t_k``) -- which covers an OVERDUE tick (woken late,
        not yet run) -- floored at ``ceil_to_grid(now) - dt`` so a stale claim
        (an emitter that overran and will skip forward) never seeds a stop in
        the past; in that stall the first frame after install samples the stop
        at ``tau >= 0`` exactly as it does today."""
        dt = float(self._limits.knot_dt_s)
        with self._plan_lock:
            claimed = self._emit_claimed_t_k
        if claimed is None:
            return None
        t_next = max(float(claimed) + dt,
                     _ceil_to_grid(time.perf_counter(), dt) - dt)
        # The first frame whose stamp is >= h (`_emit_once`: knot_time = t_k +
        # lead, on the grid) samples tau == 0.0 exactly.
        return t_next, t_next + float(sk_exec.WIRE_READ_KNOTS - 2) * dt

    def _install_stop_at_wire_horizon(self, build, **install_kw):
        """Seed a stop (hold, graceful stop) at the WIRE HORIZON and install it
        there -- I-INSTALL-1's seed rule for non-handoff installs, its ONE
        enforcement point (emit-lead P3, 2026-11-25).

        ``build(seed) -> plan`` builds the stop from a ``(pose, twist,
        accel)`` seed (it may raise ``TrajectoryInfeasible``; the caller
        handles that exactly as before). ``install_kw`` is passed to
        ``_install`` (``bump_epoch`` for the hold). Returns the installed plan.

        Frames already sent cannot be recalled, so a stop seeded at ``now``
        reaches the wire at the first unsampled stamp ``h`` while the running
        record has played on to ``h``: the promotion carries the jerk
        difference over ``(0, dt]`` at emit lead 0 and ``(dt, 2dt]`` at lead 1.
        Here the stop is seeded with the stream view's state AT ``h`` and
        installed with ``t0 = h`` and a StreamHandoff, so the record plays
        exactly to ``h`` and the stop starts on its exact state. The stop's
        first frame is the same tick as before (the first tick to sample after
        the install), so it is never later on the wire; its rest is reached up
        to that same interval later because its first part is no longer
        replaced by a step.

        Kept at ``now`` (the pre-P3 rule, bit-identical) when:
        * the firmware is not following the stream -- a guard or lane latch the
          node knows of (``_guard_frozen`` / ``_lane_frozen``): continuity with
          a stream the firmware does not play buys nothing, and seeding later
          would end the commanded hold further along the record, i.e. further
          from where the firmware is holding;
        * no emitter tick has sampled yet (nothing is on the wire).

        Race: a tick that samples between the seed and the install would play
        the record at ``h`` and the stop from ``h + dt``. The install's
        ``precondition`` (under the same ``_plan_lock`` the tick claims under)
        refuses that, and a swap of the stream plan, and the stop is re-seeded
        at the next horizon; the last attempt installs unconditionally (the
        pre-P3 lead-0 worst case, one knot of mismatch). A re-seed whose build
        is refused installs the previous attempt's stop instead.
        """
        dt = float(self._limits.knot_dt_s)
        prev = None
        for attempt in range(_WIRE_SEED_ATTEMPTS):
            horizon = None
            if not (self._guard_frozen or self._lane_frozen):
                horizon = self._wire_horizon()
            if horizon is None:
                plan = build(self._current_state())
                self._install(plan, **install_kw)
                return plan
            t_next, h = horizon
            with self._plan_lock:
                src = self._stream_plan_locked()
            try:
                plan = build(self._current_state(at_mono=h))
            except TrajectoryInfeasible:
                if prev is None:
                    raise
                plan, h = prev
                self._install(plan, t0=h, stream_handoff=True, **install_kw)
                return plan
            last = attempt == _WIRE_SEED_ATTEMPTS - 1

            def unsampled(t_next=t_next, src=src):
                claimed = self._emit_claimed_t_k
                cur = self._stream_plan_locked()
                return ((claimed is None or claimed < t_next - 0.5 * dt)
                        and cur[0] is src[0] and cur[1] == src[1])

            if self._install(plan, t0=h, stream_handoff=True,
                             precondition=None if last else unsampled,
                             **install_kw):
                return plan
            prev = (plan, h)
        return prev[0]

    def _install(self, plan, *, t0=None, require_follower_mode=False,
                 require_epoch=None, bump_epoch=False, cycle=_UNSET,
                 cycle_owner=_UNSET, reset_replans=False,
                 stream_handoff=False, precondition=None) -> bool:
        """Install ``plan`` as the active plan. Returns True iff it was installed.

        ``t0`` overrides the plan-time origin (default: ``perf_counter()`` at
        install). The follower passes its seed-sample timestamp so the plan's origin
        matches the state it was seeded from (removes the v·Δt rewind per replan);
        all other callers keep the default.

        ``require_follower_mode`` gates the install on the current mode still being a
        follower mode, re-checked UNDER ``_plan_lock`` — this closes the TOCTOU where
        a concurrent ``_on_control_mode`` installs a graceful stop while this (now
        stale) follower plan was being built, and the stale plan would otherwise
        clobber the stop. Dropped ⇒ returns False, active plan untouched.

        ``require_epoch`` is the same shape of guard for the one callback that can
        now run CONCURRENTLY with a plan_cycle solve: ``trajectory/hold`` sits on a
        reentrant group (see its creation). A solve that STARTED before a hold must
        never install over it, and the continuity check alone cannot see that —
        right after a hold the hold ramp and the plan it replaced agree well within
        the 0.06 rev bound at the live ``tau``, so an extend's joined plan passes
        ``_install_continuity_ok`` and silently RE-ARMS the throw the hold just
        cancelled. The epoch is checked under the SAME ``_plan_lock`` acquisition
        that performs the install, so there is no window between the two.

        ``bump_epoch``, ``cycle`` and ``reset_replans`` exist so the CALLER's own
        bookkeeping happens under that same acquisition rather than after it, and
        both were real defects before they did:

        * the hold used to bump the epoch in a SECOND ``_plan_lock`` block after
          this call returned. A solve already blocked on the lock inside
          ``_install(..., require_epoch=...)`` could take it in between, read the
          OLD epoch, and replace the hold ramp with the release-terminal plan —
          after which the hold bumped and returned success. The operator's cancel
          was silently undone and the throw re-armed, which is the exact failure
          the epoch exists to prevent;
        * a cycle install used to write ``self._cycle`` (and reset the replan
          budget) on the line AFTER this returned True. A hold landing in that
          window sets ``self._cycle = None`` and the caller then wrote it straight
          back, leaving the record naming a plan that is no longer active.

        ``cycle`` defaults to a sentinel rather than ``None`` because ``None`` is a
        meaningful value here (a non-cycle install clears the record).

        ``stream_handoff`` (I-INSTALL-1, 2026-10-16): when True AND the origin
        ``t0`` is still in the future at the install instant, the wire keeps
        playing what it was playing (``_stream_plan_locked`` before this
        install -- the running record, or a pending handoff a splice re-wraps)
        until ``t0`` and switches to ``plan`` there; ``plan`` is the planning
        head from now. ``_svc_install_segment`` passes it, for its
        reserved-lead fresh origins and for splices, and so does
        ``_install_stop_at_wire_horizon`` (holds, graceful stops; emit-lead
        P3), whose origin is the first unsampled stamp, so the source plays
        only frames an overdue tick still has to build. Every other install
        (guard descents, go_to_pose, go_home, the follower) leaves it False
        and so RETIRES any pending handoff at once. Either way a stop is the
        planning head from install, seeded from the stream view (the moving
        REST tail while a fresh THROW's origin is ahead), and wins.

        ``precondition`` (I-CATCH-5 bump, 2026-10-16): a zero-argument callable
        evaluated UNDER the same ``_plan_lock`` acquisition, after the epoch
        check; a falsy return drops the install (False, plan untouched). The
        catch bump's apply-time checks (record identity, no pending handoff,
        ``k_b > k_wire`` at the swap instant) ride it so nothing can move the
        wire between the check and the swap.
        """
        now = t0 if t0 is not None else time.perf_counter()
        with self._plan_lock:
            if require_follower_mode and self._current_mode not in _FOLLOWER_MODES:
                return False
            if require_epoch is not None and self._install_epoch != require_epoch:
                return False
            if precondition is not None and not precondition():
                return False
            handoff = None
            if stream_handoff and now > time.perf_counter():
                src, src_t0 = self._stream_plan_locked()
                if src is not None and src_t0 is not None:
                    handoff = StreamHandoff(src, src_t0, plan, now)
            self._handoff = handoff
            self._active_plan = plan
            self._plan_t0 = now
            # New plan ⇒ fresh realized-peak window (per-move tracking). Reset the
            # lean label to 0.0 here because holds/stops/follower installs are
            # unshaped; go_to_pose sets the real gain (config default 0.6, or the
            # per-move override) immediately after this install returns.
            #
            # The PREDICTED peaks are cleared here for the same reason and it is the
            # load-bearing half: six install paths (`_svc_hold`, `_svc_go_home`,
            # `_install_guard_descent`, `_retry_pending_stop`, `_install_graceful_stop`
            # and the follower's input-loss stop) have no FeasibilityReport to write,
            # so without this clear they left `peak_leg_*` describing the SUPERSEDED
            # plan under an already-advanced `move_seq` — a diagnostic that silently
            # attributes one plan's peaks to another (observed at the bench 2026-07-09,
            # `tests/hardware/mvp_bench_runbook.md` open item 7). Reporting 0.0 for a
            # report-less install is honest: "this install carried no prediction".
            # Every report-carrying install therefore writes AFTER `_install`.
            self._last_peak_vel_mmps = 0.0
            self._last_peak_acc_mmps2 = 0.0
            self._last_peak_jerk_mmps3 = 0.0
            self._run_peak_vel_mmps = 0.0
            self._run_peak_acc_mmps2 = 0.0
            self._run_peak_jerk_mmps3 = 0.0
            self._prev_frame_leg_acc = None
            self._lean_gain_active = 0.0
            # Per-move boundary for the /diagnose summariser: bump on every
            # NON-follower install (go_to_pose, go_home, mode-exit/input-loss
            # graceful stops, pending-stop retries) so each becomes its own row —
            # each such install RESETS the realized peaks above, and last-sample-wins
            # would otherwise report the stop's near-zero peaks as the preceding
            # move's. Follower installs (require_follower_mode) deliberately do NOT
            # bump: a SpaceMouse stream is one continuous window across its many
            # per-tick replans.
            if not require_follower_mode:
                self._move_seq += 1
            # A non-cycle install SUPERSEDES the unified cycle, so the record dies
            # with it. Without this a hold, a graceful stop or a guard descent would
            # leave `_cycle` describing a plan the emitter has stopped playing, and
            # the next splice would chain a segment onto a release that is never
            # going to happen. `_svc_install_segment` re-installs the record
            # immediately after its own `_install` returns — the same "clear here,
            # the informed caller writes after" discipline `_last_peak_*` above uses.
            if not isinstance(plan, CyclePlan):
                self._cycle = None
                self._cycle_owner = None
                # A segment warm start seeded from a plan that just got
                # superseded (a hold, a graceful stop, a legacy move) describes
                # a solve that will never happen — see the attribute's comment.
                self._segment_warm_start = None
            # The caller's own record, written HERE so it cannot be raced (see
            # the docstring). Ordered after the clear above, so a CyclePlan
            # install sets the record and a non-cycle one leaves it cleared.
            if cycle is not _UNSET:
                self._cycle = cycle
            # Written under the SAME lock and in the same order as the record it
            # describes, so `_on_dynamic_target` can never read an owner that
            # belongs to a different plan than the one it snapshots.
            if cycle_owner is not _UNSET:
                self._cycle_owner = cycle_owner
            if reset_replans:
                self._cycle_replans = 0
            if bump_epoch:
                self._install_epoch += 1
        return True

    def _make_shaper(self, gain: float) -> LeanShaper:
        """Build a lean shaper for ``gain`` (config gravity + ported cup lever arm).

        A gain ≤ 0 yields an identity shaper (``shape`` returns the base plan
        unchanged) — an explicit lean-OFF request. (The srv field default −1.0
        defers to the config gain BEFORE this is called, so the shipped default
        reaches here as 0.6.)
        """
        return LeanShaper(gain, g_mm_s2=self._gravity_mm_s2)

    def _pose_to_motor_rev(self, pose) -> np.ndarray:
        """pose_6dof → motor_rev, the EXACT chain the emitter ships (emitter.py):
        pose → (pos, rot) → leg extensions (mm) → × mm_to_rev. Used by the
        install-continuity guard so the drift check is in the same units the pump
        gates."""
        pos = np.asarray(pose[:3], dtype=float)
        rot = rotvec_to_rot_matrix(np.asarray(pose[3:6], dtype=float))
        return pose_to_leg_lengths(pos, rot, self._geom) * self._mm_to_rev

    def _pose_twist_to_motor_rev_s(self, pose, twist) -> np.ndarray:
        """(pose_6dof, twist) → motor rev/s — the RATE twin of
        ``_pose_to_motor_rev``, and the exact chain the emitter ships
        (``emitter.py``): twist → ``twist_to_leg_velocities`` (mm/s) × mm_to_rev.
        Used by the install-continuity guard's velocity term so the comparison is
        in the units the pump's v0 channel carries."""
        pos = np.asarray(pose[:3], dtype=float)
        rot = rotvec_to_rot_matrix(np.asarray(pose[3:6], dtype=float))
        return (twist_to_leg_velocities(np.asarray(twist, dtype=float),
                                        pos, rot, self._geom)
                * self._mm_to_rev)

    def _active_move_in_flight(self) -> bool:
        """True iff the active plan is a MOVE (not a hold) with time remaining —
        inspected the way ``trajectory/status`` reports plan_kind/time_remaining."""
        with self._plan_lock:
            plan = self._active_plan
            t0 = self._plan_t0
        if plan is None or t0 is None or plan.kind != 'move':
            return False
        return (plan.total_duration - (time.perf_counter() - t0)) > 0.0

    def _svc_hold(self, request, response):
        """``trajectory/hold``: freeze at the current pose (profiled decel-to-rest).

        Rejected in a follower mode (SPACEMOUSE/GUI): the streaming input would
        supersede this hold within one 40 Hz tick, so a hold there is a mode
        confusion — exit the follower mode (which installs a graceful stop) instead.
        Mirrors ``go_to_pose``'s WRONG_MODE rationale.
        """
        if self._current_mode in _FOLLOWER_MODES:
            response.success = False
            response.message = (
                'in a follower mode the input stream would supersede this within '
                'one tick — exit the mode (graceful stop) instead')
            return response
        if self._lane_recovery == 'in_progress':
            # Only while recovering: a hold would replace the converging descent and
            # the bridge's step 1 would time out. While merely latched a hold stays
            # allowed -- it is how skill_node stops the walk (T1).
            response.success = False
            response.message = self._lane_frozen_msg()
            self.get_logger().error(f"hold refused: {response.message}")
            return response
        if not self._seeded:
            response.success = False
            response.message = 'not streaming/seeded — cannot hold'
            return response
        # Seeded and installed at the wire horizon (I-INSTALL-1, emit-lead P3):
        # the running record plays exactly to the first unsampled stamp and the
        # hold starts on its state there (seed at now while a guard or lane
        # latch is known -- see `_install_stop_at_wire_horizon`).
        #
        # Cancel any solve that started before this hold, in the SAME lock
        # acquisition that swaps the plan (`bump_epoch`). A second acquisition
        # after the install left a window in which a solve already blocked on
        # the lock could take it, read the OLD epoch, and overwrite the hold
        # ramp with the release-terminal plan it had been asked to abandon —
        # the operator's cancel silently undone. Only the hold bumps the epoch:
        # it is the only callback that can execute during a solve, so it is the
        # only one whose arrival can invalidate a solve's premise.
        try:
            self._install_stop_at_wire_horizon(
                lambda seed: planner.build_hold(seed, self._limits, self._geom),
                bump_epoch=True)
        except TrajectoryInfeasible as e:
            self._last_rejection = str(e)
            # skill_node, the only caller, logs the refusal as its END line.
            self.get_logger().debug(f"hold rejected: {e}")
            response.success = False
            response.message = str(e)
            return response
        response.success = True
        response.message = 'holding at current pose' + self._wire_state_suffix()
        # skill_node (the usual caller) reports its own END line; DEBUG here.
        self.get_logger().debug("hold installed at the current pose")
        return response

    def _svc_levelled_activate_targets(self, request, response):
        """``trajectory/levelled_activate_targets`` (BUG-130, C-LEVEL-1.A, E9).

        The six Leg targets (rev, the emitter's ``motor_rev`` convention) of the
        Levelled Active pose: ``_pose_to_motor_rev(_corrected_neutral_pose())``,
        i.e. the corrected neutral through the exact chain the emitter ships, so
        the STANDBY hold seeded after the rise emits the same numbers (a
        bumpless arm, and a first ``go_home`` of about nothing). Reuses E5's
        ``_corrected_neutral_pose`` so there is no new correction call site.

        Refused, never clipped and never replaced by the constant pose:
        * no correction loaded (``_gravity_correction_loaded``, the applier's own
          answer, C-LEVEL-1.O) -- the remedy is ``level``;
        * a Leg outside ``ACTIVATE_TO_BAND_REV`` of the constant Active pose
          (the can-bridge firmware's band; it would refuse the RPC anyway) --
          the message names each Leg and its size: a correction near 2 deg at
          the neutral means the Level itself is wrong.
        """
        response.leg_targets_rev = []
        if not self._gravity_correction_loaded:
            response.success = False
            response.message = (
                'no levelling correction is loaded in trajectory_node '
                '(no usable /gravity_offset since it started)')
            return response
        targets = [float(v) for v in
                   self._pose_to_motor_rev(self._corrected_neutral_pose())]
        refusal = levelled_activate_band_refusal(targets)
        if refusal is not None:
            response.success = False
            response.message = refusal
            return response
        deltas = [t - float(c) for t, c in
                  zip(targets, hw.JB_OP_ACTIVATE_POSITION_REVS)]
        worst = max(range(len(deltas)), key=lambda i: abs(deltas[i]))
        response.success = True
        response.leg_targets_rev = targets
        response.message = (
            f'Levelled Active pose: Leg deltas from the constant '
            f'[{", ".join(f"{d:+.4f}" for d in deltas)}] rev '
            f'(largest Leg {worst}, {deltas[worst]:+.4f} rev)')
        return response

    def _svc_go_home(self, request, response):
        """``trajectory/go_home``: profiled return to the neutral active pose.

        Rejected in a follower mode (SPACEMOUSE/GUI): the streaming input would
        supersede this move within one 40 Hz tick, so a go_home there is a mode
        confusion — exit the follower mode (which installs a graceful stop) instead.
        Mirrors ``go_to_pose``'s WRONG_MODE rationale.

        The target is the neutral pose in the **levelled** frame (C-LEVEL-1 ingest
        E5, ``_corrected_neutral_pose``). With a correction loaded this is a real
        move, not a no-op: ACTIVATE parks the legs at the IK of the *uncorrected*
        neutral, so the first ``go_home`` after a ``level`` walks the worst leg
        ~2.77 mm (0.039 rev) over the go_home profile. Expected, and visible in
        ``/leg_setpoint_echo``.
        """
        # A hold can now land DURING this solve (it is on a reentrant group), and
        # a move installed over it would undo the operator's cancel. Same guard as
        # the cycle path: capture the epoch at entry, refuse at the install.
        with self._plan_lock:
            epoch0 = self._install_epoch
        if self._guard_frozen:                       # FIX 1 — refuse while latched
            response.success = False
            response.message = self._guard_frozen_msg()
            self.get_logger().error(f"go_home refused: {response.message}")
            return response
        if self._lane_frozen:
            response.success = False
            response.message = self._lane_frozen_msg()
            self.get_logger().error(f"go_home refused (lane): {response.message}")
            return response
        if self._current_mode in _FOLLOWER_MODES:
            response.success = False
            response.message = (
                'in a follower mode the input stream would supersede this within '
                'one tick — exit the mode (graceful stop) instead')
            self.get_logger().error(f"go_home refused: {response.message}")
            return response
        if not self._seeded:
            response.success = False
            response.message = 'not streaming/seeded — cannot go home'
            self.get_logger().error(f"go_home refused: {response.message}")
            return response
        try:
            plan = planner.build_return_to_neutral(
                self._current_state(), self._corrected_neutral_pose(),
                self._go_home_duration_s, self._limits, self._geom)
        except TrajectoryInfeasible as e:
            self._last_rejection = str(e)
            self.get_logger().error(f"go_home rejected: {e}")
            response.success = False
            response.message = str(e)
            return response
        if not self._install(plan, require_epoch=epoch0):
            response.success = False
            response.message = (
                'a trajectory/hold landed while this go_home was planning — the '
                'hold keeps the wire')
            return response
        response.success = True
        response.message = (f'returning to neutral (0,0,{self._neutral_pose[2]:.0f}) '
                            f'over {self._go_home_duration_s:.2f}s'
                            + self._wire_state_suffix())
        self.get_logger().info(
            f"go_home: returning to neutral over "
            f"{self._go_home_duration_s:.1f} s")
        return response

    # ═══════════════════════════════════════════════════════════
    # Move services (Phase 2)
    # ═══════════════════════════════════════════════════════════

    def _pose_from_msg(self, pose_msg) -> np.ndarray:
        """geometry_msgs/Pose → pose_6dof ``[x, y, z, rx, ry, rz]`` (mm, rad rotvec).

        **This is the ingest converter for EXTERNAL request poses only** — the
        ``go_to_pose`` (E3) and ``timed_target`` (E4) service targets — so it
        applies the C-LEVEL-1 levelling correction to the rotation here, once,
        before the pose can reach a planner entry. Position passes through
        untouched.

        Never call this on a *derived* pose (an FK seed, a sampled plan state).
        Every ROS ``Pose`` reaching this node comes from outside it, which is what
        makes correcting inside the converter the fail-safe placement: a future
        external service that reuses it is corrected by construction, and the
        omission — not double-application — is the failure this contract closes
        (four of the six ingest surfaces were uncorrected before 2026-07-25).

        C-LEVEL-2: the map residual is read at this request's **own** x/y — a
        displaced ``go_to_pose`` gets the residual of where it is going, not of
        where the platform is holding.
        """
        p = pose_msg.position
        q = pose_msg.orientation
        rot = quat_to_rot_matrix(float(q.w), float(q.x), float(q.y), float(q.z))
        rotvec = rot_matrix_to_rotvec(rot)
        intent = np.array(
            [float(p.x), float(p.y), float(p.z),
             float(rotvec[0]), float(rotvec[1]), float(rotvec[2])])
        try:
            correction = levelling.correction_for_pose(
                self._gravity_offset, self._active_tilt_map(), intent)
        except tilt_map.TiltMapError as exc:
            correction = self._tilt_map_degraded('E3/E4 request pose', exc)
        return levelling.correct_pose(intent, correction)

    def _intent_orientation(self, commanded_pose) -> Quaternion:
        """The EGRESS converter — the exact inverse of :meth:`_pose_from_msg`.

        ``commanded_pose`` is a sampled plan state, i.e. the CORRECTED frame
        (``R_gravity @ R_request``). This returns the request's own orientation
        as a quaternion, so a consumer can compare what is commanded against
        what it is about to command without re-deriving C-LEVEL-1 on its side.

        Published on ``trajectory/commanded_pose`` (see the publisher comment in
        ``__init__`` for why the orientation is on the wire at all). The
        quaternion encoding is the same ``rotvec → matrix → quat`` round trip
        ``_pose_from_msg`` decodes with, single-sourced through the ik_solver
        helpers rather than hand-rolled.

        A degraded tilt map takes the SAME path the ingest takes — one shared
        ``_tilt_map_degraded`` counter, one WARN policy — so a map that cannot be
        evaluated leaves this reporting the identity-corrected frame rather than
        raising inside a 5 Hz timer."""
        pose = np.asarray(commanded_pose, dtype=float)
        try:
            correction = levelling.correction_for_pose(
                self._gravity_offset, self._active_tilt_map(), pose)
        except tilt_map.TiltMapError as exc:
            correction = self._tilt_map_degraded('commanded_pose egress', exc)
        intent = levelling.uncorrect_pose(pose, correction)
        w, x, y, z = rot_matrix_to_quat(
            rotvec_to_rot_matrix(np.asarray(intent[3:6], dtype=float)))
        return Quaternion(w=float(w), x=float(x), y=float(y), z=float(z))

    def _svc_go_to_pose(self, request, response):
        """``trajectory/go_to_pose``: a profiled point-to-point move (TRAJECTORY mode).

        Rejects loudly — never silently — when the node is not in TRAJECTORY mode
        (``WRONG_MODE``); not yet seeded or the telemetry is stale (``STALE_STATE``);
        a move is already in flight (``BUSY`` — Phase 2 accepts moves only from a
        hold); the commanded state drifted while the gate ran (``STALE_STATE``); or
        the move is infeasible (the gate code, with ``min_duration_s`` on ``TOO_FAST``).
        """
        # A hold can now land DURING this solve (it is on a reentrant group), and
        # a move installed over it would undo the operator's cancel. Same guard as
        # the cycle path: capture the epoch at entry, refuse at the install.
        with self._plan_lock:
            epoch0 = self._install_epoch
        response.planned_duration_s = 0.0
        response.min_duration_s = 0.0
        # FIX 1 — refuse any advancing move while a guard E-STOP is latched.
        if self._guard_frozen:
            response.accepted = False
            response.code = _GUARD_LATCHED
            response.message = self._guard_frozen_msg()
            self._last_rejection = response.message
            self.get_logger().error(response.message)
            return response
        if self._lane_frozen:
            response.accepted = False
            response.code = _GUARD_LATCHED
            response.message = self._lane_frozen_msg()
            self._last_rejection = response.message
            self.get_logger().error(response.message)
            return response
        # Gate: TRAJECTORY mode only. A move from STANDBY/SPACEMOUSE is a
        # mode confusion — reject rather than move unexpectedly.
        if self._current_mode != _MOVE_MODE:
            response.accepted = False
            response.code = feas.WRONG_MODE
            response.message = (f"go_to_pose requires {_MOVE_MODE} mode "
                                f"(current mode '{self._current_mode}')")
            self._last_rejection = response.message
            self.get_logger().error(response.message)
            return response
        if not self._seeded:
            response.accepted = False
            response.code = feas.STALE_STATE
            response.message = 'not streaming/seeded — cannot plan a move'
            self._last_rejection = response.message
            self.get_logger().error(response.message)
            return response
        # Telemetry-staleness gate: the seed that drives the plan is only as fresh
        # as robot_state. If telemetry has gone stale, the sampled seed pose may no
        # longer match the platform — refuse to plan a move on it.
        if not self._robot_state_fresh():
            response.accepted = False
            response.code = feas.STALE_STATE
            response.message = 'robot_state telemetry stale — cannot plan a move'
            self._last_rejection = response.message
            self.get_logger().error(response.message)
            return response
        # Phase-2 BUSY restriction (temporary; lifted by Phase 3/5 move-supersede):
        # accept a move only from a hold. Superseding an in-flight move needs the
        # follower's C2 chaining, which is not wired yet — reject loudly instead of
        # jumping the commanded state.
        if self._active_move_in_flight():
            response.accepted = False
            response.code = _BUSY
            response.message = ('a move is in flight — Phase 2 accepts moves only '
                                'from hold; supersede arrives with Phase 3/5')
            self._last_rejection = response.message
            self.get_logger().error(response.message)
            return response

        try:
            target = self._pose_from_msg(request.pose)
        except Exception as e:  # noqa: BLE001 — malformed request
            response.accepted = False
            response.code = feas.UNREACHABLE
            response.message = f'malformed target pose: {e}'
            self._last_rejection = response.message
            self.get_logger().error(response.message)
            return response

        duration = float(request.duration_s)
        # Reject a non-finite requested duration up front (NaN/Inf sail through the
        # `> 0.0` test and every downstream numeric comparison). Loud TOO_FAST.
        if not np.isfinite(duration):
            response.accepted = False
            response.code = feas.TOO_FAST
            response.message = 'non-finite duration_s'
            self._last_rejection = response.message
            self.get_logger().error(response.message)
            return response
        # Effective lean gain (Phase 4 A/B). A negative request.lean_gain defers to
        # the configured JB_TRAJ_LEAN_GAIN; a non-negative value overrides it,
        # clamped to [0, 1]. Shaping runs BEFORE validate inside build_move, so the
        # gate measures the shaped leg peaks (the canonical ordering invariant).
        req_gain = float(request.lean_gain)
        gain = (self._config_lean_gain if (not np.isfinite(req_gain)
                                           or req_gain < 0.0)
                else min(1.0, max(0.0, req_gain)))
        shaper = self._make_shaper(gain)
        try:
            plan, report = planner.build_move(
                self._current_state(), target,
                duration if duration > 0.0 else None,
                self._limits, self._geom, shaper=shaper,
                retime_model=self._retime_model)
        except TrajectoryInfeasible as e:
            response.accepted = False
            response.code = e.code
            response.message = str(e)
            response.min_duration_s = float(e.min_duration_s)
            self._last_rejection = str(e)
            self.get_logger().error(f"go_to_pose rejected: {e}")
            return response

        # Install-continuity guard. build_move seeds from _current_state() at entry,
        # but the full gate still takes real wall time while the emitter keeps
        # streaming the OLD plan: after the 2026-07-16/17 planning speedups
        # (component-form Jacobian cross + 80-sample unshaped gate + batched shaped
        # gate + retiming-model search) an unshaped move runs ~2 validate passes
        # (~0.1 s offline-measured) and a shaped (lean-gain>0) move runs the
        # retiming model + ONE verify pass (~90 ms measured; the legacy 6-pass
        # fallback is ~0.23 s — the drift window this guard protects
        # against). If the commanded
        # state moved during planning, installing this plan would jump u0 from the
        # drifted live position back to
        # the stale seed — a transient both the pump/firmware step gates could still
        # pass. Re-sample now and reject if the plan's t=0 commanded position has
        # drifted from the live one (compared in motor_rev, the pump's units).
        drift = float(np.max(np.abs(
            self._pose_to_motor_rev(plan.state_at(0.0)[0])
            - self._pose_to_motor_rev(self._current_state()[0]))))
        continuity_bound = (0.25 * feas.STEP_BOUND_MARGIN
                            * hw.JB_OP_MAX_POSITION_STEP_REV)
        if drift > continuity_bound:
            response.accepted = False
            response.code = feas.STALE_STATE
            response.message = 'commanded state moved during planning — retry'
            self._last_rejection = response.message
            self.get_logger().error(
                f"{response.message} (drift {drift:.3f} rev > "
                f"{continuity_bound:.3f})")
            return response

        if not self._install(plan, require_epoch=epoch0):   # bumps _move_seq
            response.accepted = False
            response.code = _SUPERSEDED_BY_HOLD
            response.message = (
                'a trajectory/hold landed while this go_to_pose was planning — '
                'the hold keeps the wire')
            return response
        # Record the accepted plan's measured leg peaks (from the report build_move
        # returned — no second ~350 ms validate) for trajectory/diagnostics. AFTER
        # `_install`, which clears them: writing first would be erased, and the
        # ordering is the same one `_plan_and_install_timed` / `_plan_and_install_catch`
        # already use.
        self._last_peak_vel_mmps = report.peak_leg_vel_mmps
        self._last_peak_acc_mmps2 = report.peak_leg_acc_mmps2
        self._last_peak_jerk_mmps3 = report.peak_leg_jerk_mmps3
        self._lean_gain_active = gain    # label this move's A/B arm (install reset it)
        response.accepted = True
        response.code = feas.OK
        response.planned_duration_s = float(plan.total_duration)
        response.message = (
            f"move accepted: target (x={target[0]:.1f} y={target[1]:.1f} "
            f"z={target[2]:.1f} mm) over {plan.total_duration:.3f}s "
            f"(lean_gain={gain:.2f})" + self._wire_state_suffix())
        self.get_logger().info(
            f"go_to_pose: moving to x={target[0]:.1f} y={target[1]:.1f} "
            f"z={target[2]:.1f} mm over {plan.total_duration:.2f} s")
        return response

    def _wire_state_suffix(self) -> str:
        """A5 (ARMING_CONTRACT): '' when the wire is armed; a loud marker when
        an accepted motion command is about to execute into a dropped stream.

        Acceptance here is a PLANNING verdict — this node cannot refuse on a
        disarmed wire (streaming-while-disarmed is the legal pre-arm phase of
        the documented flow) — but it must never be SILENT about it: on
        2026-07-15 a full battery was "accepted" and fully emitted with
        mpc_active=0, zero motion, and zero warnings anywhere.
        """
        if self._wire_armed:
            return ""
        self.get_logger().warning(
            "motion command accepted while the wire is DISARMED (mpc_active=0) "
            "— the emitted setpoints are NOT reaching the legs. Arm via the "
            "orchestrator (auto-arm on ACTIVE entry) or "
            "ros2 service call /set_setpoint_output std_srvs/srv/SetBool "
            "\"{data: true}\"",
            throttle_duration_sec=5.0)
        return " [wire DISARMED — setpoints not reaching the legs]"

    def _svc_set_limits(self, request, response):
        """``trajectory/set_limits``: ramp the session leg limits (0 ⇒ keep).

        Each requested limit is clamped to its YAML hard ceiling before it takes
        effect — a runtime request can never raise a limit past the pinned
        physical envelope. Swapping the (immutable, frozen) limits reference is
        atomic; the emitter and service handlers read whichever value is current.
        """
        v = request.leg_vel_limit_mmps
        a = request.leg_acc_limit_mmps2
        j = request.leg_jerk_limit_mmps3
        new_limits = self._limits.with_sitting_limits(
            leg_vel_mmps=v if v > 0.0 else None,
            leg_acc_mmps2=a if a > 0.0 else None,
            leg_jerk_mmps3=j if j > 0.0 else None)
        self._limits = new_limits
        response.success = True
        response.applied_vel_limit_mmps = new_limits.leg_vel_mmps
        response.applied_acc_limit_mmps2 = new_limits.leg_acc_mmps2
        response.applied_jerk_limit_mmps3 = new_limits.leg_jerk_mmps3
        response.message = (
            f"limits: vel={new_limits.leg_vel_mmps:.1f} mm/s "
            f"acc={new_limits.leg_acc_mmps2:.1f} mm/s² "
            f"jerk={new_limits.leg_jerk_mmps3:.0f} mm/s³ "
            f"(ceilings {new_limits.leg_vel_ceiling_mmps:.0f}/"
            f"{new_limits.leg_acc_ceiling_mmps2:.0f}/"
            f"{new_limits.leg_jerk_ceiling_mmps3:.0f})")
        self.get_logger().info(
            f"leg limits set: {new_limits.leg_vel_mmps:.0f} mm/s, "
            f"{new_limits.leg_acc_mmps2:.0f} mm/s², "
            f"{new_limits.leg_jerk_mmps3:.0f} mm/s³ (ceilings "
            f"{new_limits.leg_vel_ceiling_mmps:.0f}/"
            f"{new_limits.leg_acc_ceiling_mmps2:.0f}/"
            f"{new_limits.leg_jerk_ceiling_mmps3:.0f})")
        return response

    # ═══════════════════════════════════════════════════════════
    # Timed targets + catch (Phase 5)
    # ═══════════════════════════════════════════════════════════

    def _ros_clock_s(self) -> float:
        """This node's ROS clock, in seconds (the estimator's injected clock)."""
        return self.get_clock().now().nanoseconds / 1e9

    def _measure_clock_offset(self) -> float:
        """Median (perf_counter − ROS-clock) offset.

        perf_counter is CLOCK_MONOTONIC; the ROS clock is the node's wall clock.
        A ROS-domain arrival time ``t_ros`` maps to the emitter's perf domain as
        ``t_ros + offset``. Sampled a few times and median-filtered to shrug off a
        scheduler hiccup between the two reads.  The estimator itself lives in
        ``jugglebot.clock_offset`` — shared with ``catch_coordinator_node``,
        which carried a character-identical copy until 2026-08-01.
        """
        return clock_offset.measure_offset(self._ros_clock_s)

    def _refresh_clock_offset(self) -> None:
        """Periodically re-measure the offset to track drift (median of last 20).

        Logs the STEP SIZE (µs) this refresh applies to ``_ros_to_perf_offset``
        — the C2FF spec's ``knot_epoch_us`` stamp (:meth:`_perf_to_epoch_us`)
        reads this one attribute per emitted frame, so it is bit-for-bit
        constant between refreshes by construction (one Python attribute, one
        read) and steps ONLY here, at most once per
        :data:`clock_offset.REFRESH_PERIOD_S`. The step is normally a handful
        of µs (clock drift over 30 s); logging it turns "is the stamp
        step-free" from an assumption into a number an operator can check.
        """
        prev = self._ros_to_perf_offset
        self._ros_to_perf_offset = clock_offset.refresh_offset(
            self._clock_offset_history, self._ros_clock_s)
        step_us = (self._ros_to_perf_offset - prev) * 1e6
        # DEBUG (recorded, not shown) unless the step is big enough to matter:
        # 320 refreshes across the 09-13..09-29 sittings stepped median 0.0,
        # p99 0.2, max 3.3 us, so 100 us is ~30x anything seen yet still only
        # 0.4 % of a 25 ms knot.
        # One call site per severity: Foxy's rclpy raises ValueError if a call
        # site's severity changes (skill_node._log_at's docstring).
        msg = (f"clock offset refreshed: {step_us:+.1f} us step "
               f"({prev:.6f} -> {self._ros_to_perf_offset:.6f} s) — every "
               "knot_epoch_us stamp in the next "
               f"{clock_offset.REFRESH_PERIOD_S:.0f} s carries this new offset "
               "unchanged")
        if abs(step_us) >= _CLOCK_STEP_WARN_US:
            self.get_logger().warning(msg)
        else:
            self.get_logger().debug(msg)

    def _perf_to_epoch_us(self, t_perf: float) -> int:
        """``t_perf`` (a ``perf_counter()`` instant) as CLOCK_REALTIME µs.

        The C2FF spec's ``knot_epoch_us`` stamp: ``offset = perf - ros`` (the
        filtered estimator's convention, ``jugglebot.clock_offset``), so
        ``ros_epoch_s = t_perf - offset``. The SAME wall clock
        ``t_origin_us`` on the wire is anchored to (the ROS node clock, i.e.
        ``CLOCK_REALTIME`` absent ``use_sim_time`` — this node never sets it).
        """
        return round((float(t_perf) - self._ros_to_perf_offset) * 1e6)

    def _ros_time_to_perf(self, ros_time) -> float:
        """THE ROS-clock → perf_counter conversion point (plan Architecture).

        ``ros_time`` is a ``builtin_interfaces/Time`` (``.sec`` / ``.nanosec``).
        NO production caller since the timed_target service moved to a relative
        ``lead_time_s`` (perf-anchored at handler entry) — the emitter and catch
        path were already perf-domain. Retained so any future ROS-clock-timed
        surface still has exactly one crossing point.
        """
        ros_sec = float(ros_time.sec) + float(ros_time.nanosec) * 1e-9
        return ros_sec + self._ros_to_perf_offset

    def _install_continuity_ok(self, plan, tau: float = 0.0,
                               at_mono=None) -> bool:
        """True iff ``plan`` at ``tau`` still matches the live commanded state — on
        the LEGS (in motor_rev, the pump's units) and, when the plan carries one, on
        the HAND.

        The seed is sampled at service/callback entry but the plan installs a few ms
        later while the emitter streams the OLD plan; if the commanded state drifted
        past the guard bound during planning, installing would jump u0 from the live
        position back to the stale seed. The fast ``validate_follow`` gate keeps that
        window small — single-digit ms typical, worst case tens of ms with an appended
        stop-stretch — so a normal supersede's drift stays ≪ bound and passes; this
        guard is what makes the claim safe, rejecting ``STALE_STATE`` on a drift
        > 0.06 rev rather than jumping u0. Same bound (0.06 rev) as ``go_to_pose``.

        ``tau`` is where on the INCOMING plan's clock the comparison is taken. It is
        0.0 for a fresh origin — the plan starts now — and ``now − t0`` for a
        SAME-ORIGIN re-install (the unified cycle's EXTEND and REPLAN, whose head is
        bit-identical to what is already streaming and whose t = 0 is therefore in
        the past). Comparing a same-origin re-install at 0.0 would measure the whole
        elapsed window as "drift" and refuse every chain.

        ``at_mono`` is the instant the LIVE side is read at (default now). The
        skill stack's handed-over installs (I-INSTALL-1) pass the new origin
        ``t0``: the wire switches there, so the step that matters is the
        running record's state AT ``t0`` against knot 0, not its state at the
        install instant (which it keeps playing through).

        **The hand term (plan Phase 4).** Until the unified cycle there was one
        commanded channel and a pose check covered it. A ``CyclePlan`` swap also
        steps the SLIDER, and a hand discontinuity is not visible in any leg
        coordinate: the platform can be perfectly continuous while the hand jumps.
        The reference is :meth:`_commanded_hand_state` — the active plan's hand when
        one is streaming, the last shipped rev when a hand plan is installed but has
        not emitted yet, the measured axis-6 position when neither.

        **The bound is scaled exactly like the leg term above, and that is the
        point.** The legs take ``0.25 × STEP_BOUND_MARGIN × MAX_POSITION_STEP_REV``
        = 0.25 × 0.80 × 0.3 = **0.06 rev**, i.e. a quarter of the margin-discounted
        step the pump would refuse. The hand's pump gate is
        ``hand_vel_limit_rps × knot_dt`` = 200 × 0.025 = 5.0 rev, so the same
        fraction of it is **1.0 rev**. Charging the FULL pump gate here (as this
        did until 2026-09-04) admitted a 5.0 rev install discontinuity — 2× the
        firmware's ``MAX_DEVIATION_HAND_REV`` (2.5) and 2.5× ``MAX_LEAD_HAND_REV``
        (2.0), i.e. a step the guard would E-STOP on and this gate would wave
        through. At 1.0 rev the admitted worst case sits at half the lead clamp and
        40 % of the E-STOP band, with the same headroom-to-refusal ratio the legs
        have carried since the guard landed. A plan with no hand track skips the
        term entirely, so every legacy install is byte-identical to before.

        **The velocity terms (2026-09-05), and why POSITION alone was a hole.**
        Until they landed this compared POSITIONS only, so a plan whose knot-0
        VELOCITY was a fiction installed unremarked — a position matches to the
        micron across a velocity step, which is precisely what the emitter's v0/v1
        channels then ship to the pump. That is a CLASS, not a case: the
        settle-from-rest defect (``_cycle_start_state``, same day) was one
        instance, where an inert rest predicate handed the QP an exact zero
        acceleration and a forward-mapped non-zero velocity on the same window.
        So the guard grows the rate twin of each term it already had, at the same
        0.25 × ``STEP_BOUND_MARGIN`` fraction of the per-knot bound the pump
        implies: legs ``0.25 × 0.80 × MAX_POSITION_STEP_REV / knot_dt`` =
        **2.4 rev/s**, hand ``0.25 × 0.80 × hand_vel_limit_rps`` = **40 rev/s**.
        MEASURED (2026-09-05, probe): NEW-from-rest Δ = 0.0000 rev/s, EXTEND and
        REPLAN same-origin re-installs Δ = 0.0000 rev/s (their heads are
        bit-identical by construction), so every path that passes today passes
        with the whole bound as margin. The hand rate term is charged only when
        the LIVE plan carries a hand track too — otherwise the reference rate is
        the measured axis-6 velocity, i.e. encoder noise on a held slider.
        """
        self._continuity_detail = ''
        plan_pose, plan_twist, _ = plan.state_at(tau)
        live_pose, live_twist, _ = self._current_state(at_mono=at_mono)
        drift = float(np.max(np.abs(
            self._pose_to_motor_rev(plan_pose)
            - self._pose_to_motor_rev(live_pose))))
        bound = 0.25 * feas.STEP_BOUND_MARGIN * hw.JB_OP_MAX_POSITION_STEP_REV
        if drift > bound:
            self._continuity_detail = ('leg position drift %.4f rev > %.4f'
                                       % (drift, bound))
            return False
        vel_drift = float(np.max(np.abs(
            self._pose_twist_to_motor_rev_s(plan_pose, plan_twist)
            - self._pose_twist_to_motor_rev_s(live_pose, live_twist))))
        vel_bound = (0.25 * feas.STEP_BOUND_MARGIN
                     * hw.JB_OP_MAX_POSITION_STEP_REV / self._limits.knot_dt_s)
        if vel_drift > vel_bound:
            self._continuity_detail = ('leg velocity drift %.4f rev/s > %.4f'
                                       % (vel_drift, vel_bound))
            return False
        hand_at = getattr(plan, 'hand_at', None)
        if hand_at is None:
            return True
        reference, ref_vel = self._commanded_hand_state(at_mono=at_mono)
        if reference is None:
            # Neither commanded nor measured: nothing to be continuous WITH. Refuse
            # rather than wave it through — installing a hand track blind is exactly
            # the step the firmware's MAX_DEVIATION_HAND guard E-STOPs on.
            self._continuity_detail = 'no hand reference (neither commanded nor measured)'
            return False
        hand_bound = (0.25 * feas.STEP_BOUND_MARGIN
                      * self._limits.hand_vel_limit_rps
                      * self._limits.knot_dt_s)
        hand_rev, hand_vel = hand_at(tau)
        hand_drift = abs(float(hand_rev) - float(reference))
        if hand_drift > hand_bound:
            self._continuity_detail = ('hand position drift %.4f rev > %.4f'
                                       % (hand_drift, hand_bound))
            return False
        # The hand VELOCITY term needs a reference that is itself a hand-track
        # rate: sources (2) and (3) of `_commanded_hand_state` report the last
        # shipped rev's measured rate, which is encoder noise on a held slider
        # rather than a commanded velocity, so charging a plan against it would
        # refuse the first cycle install of every session for a sensor reason.
        with self._plan_lock:
            # Same view as the reference/drift reads above (the wire's plan).
            live_hand_track = getattr(self._stream_plan_locked()[0], 'hand_at',
                                      None) is not None
        if not live_hand_track:
            return True
        hand_vel_bound = (0.25 * feas.STEP_BOUND_MARGIN
                          * self._limits.hand_vel_limit_rps)
        hand_vel_drift = abs(float(hand_vel) - float(ref_vel))
        if hand_vel_drift > hand_vel_bound:
            self._continuity_detail = ('hand velocity drift %.4f rev/s > %.4f'
                                       % (hand_vel_drift, hand_vel_bound))
            return False
        return True

    def _publish_target_feedback(self, accepted: bool, code: str, reason: str,
                                 arrival_perf: float, source: str) -> None:
        """Publish accept/reject feedback for a timed/catch target.

        ``arrival_perf`` is the correlation key catch_coordinator_node matches
        against its last submission; on a reject it drives the feasibility blacklist.
        """
        fb = TargetFeedback()
        fb.accepted = bool(accepted)
        fb.code = str(code)
        fb.reason = str(reason)
        fb.arrival_time = float(arrival_perf)
        fb.source = str(source)
        self.target_feedback_pub.publish(fb)

    def _plan_and_install_timed(self, target, twist, arrival_perf, *,
                                hold_after, source, neutral=None):
        """Build a timed plan to ``(target, twist)`` arriving at ``arrival_perf`` and
        install it (supersede-safe). Returns ``(accepted, code, message, planned_s,
        min_s)`` and always publishes ``trajectory/target_feedback``.

        The plan is seeded from the current sampled state and installed with
        ``t0 = seed_mono``, so the reach segment's end (the target) lands at wall
        time ``seed_mono + lead = arrival_perf`` and the plan-time origin matches the
        seed sample — a clean C2 replan even mid-move (no BUSY restriction: the fast
        ``build_timed`` gate keeps the install window to single-digit ms typical
        [guard-bounded; worst case tens of ms with an appended stop-stretch], unlike
        the ~377 ms analytic gate that forced ``go_to_pose``'s BUSY guard).
        """
        # A hold can now land DURING this solve (it is on a reentrant group), and
        # a move installed over it would undo the operator's cancel. Same guard as
        # the cycle path: capture the epoch at entry, refuse at the install.
        with self._plan_lock:
            epoch0 = self._install_epoch
        seed_mono = time.perf_counter()
        lead = arrival_perf - seed_mono
        try:
            plan, report = planner.build_timed(
                self._current_state(), target, twist, lead,
                self._limits, self._geom,
                hold_after=hold_after, neutral_pose=neutral)
        except TrajectoryInfeasible as e:
            self._last_rejection = str(e)
            self.get_logger().error(f"{source} target rejected: {e}")
            self._publish_target_feedback(False, e.code, str(e), arrival_perf, source)
            return False, e.code, str(e), 0.0, float(e.min_duration_s)
        if not self._install_continuity_ok(plan):
            msg = ('commanded state moved during planning (%s) — retry'
                   % (self._continuity_detail,))
            self._last_rejection = msg
            self.get_logger().error(msg)
            self._publish_target_feedback(
                False, feas.STALE_STATE, msg, arrival_perf, source)
            return False, feas.STALE_STATE, msg, 0.0, 0.0
        if not self._install(plan, t0=seed_mono, require_epoch=epoch0):
            msg = ('a trajectory/hold landed while this timed_target was planning — '
                   'the hold keeps the wire')
            self._last_rejection = msg
            self._publish_target_feedback(
                False, _SUPERSEDED_BY_HOLD, msg, arrival_perf, source)
            return False, _SUPERSEDED_BY_HOLD, msg, 0.0, 0.0
        # Record the accepting plan's PREDICTED leg peaks (from the report build_timed
        # returned — no second gate pass) for trajectory/diagnostics, exactly as
        # _svc_go_to_pose does; the install above resets only the REALIZED peaks.
        self._last_peak_vel_mmps = report.peak_leg_vel_mmps
        self._last_peak_acc_mmps2 = report.peak_leg_acc_mmps2
        self._last_peak_jerk_mmps3 = report.peak_leg_jerk_mmps3
        # Install-latency (perf_counter − seed_mono) for the bench p95 — DEBUG only, so
        # it never costs the hot path but is captured when a session runs at DEBUG.
        self.get_logger().debug(
            f"{source} timed install latency "
            f"{(time.perf_counter() - seed_mono) * 1e3:.1f} ms")
        self._publish_target_feedback(True, feas.OK, '', arrival_perf, source)
        return True, feas.OK, 'timed target accepted', float(lead), 0.0

    def _svc_timed_target(self, request, response):
        """``trajectory/timed_target``: reach a pose at a velocity ``lead_time_s``
        seconds after service receipt (a RELATIVE lead — the absolute arrival is
        computed here as ``perf_counter()`` at handler entry + ``lead_time_s``).

        TRAJECTORY mode only (else ``WRONG_MODE``). Rejects loudly on a stale/absent
        seed (``STALE_STATE``), a non-finite/malformed ``lead_time_s``
        (``UNREACHABLE``), a non-positive or too-tight lead (``TOO_FAST`` with the
        achievable ``min_duration_s``), or an infeasible/out-of-workspace target. Supersedes an
        in-flight plan by design — NO ``BUSY`` restriction, because the fast
        ``build_timed`` gate installs shortly after the seed sample (single-digit ms
        typical, guard-bounded — install-continuity rejects ``STALE_STATE`` on a drift
        > 0.06 rev; worst case tens of ms with an appended stop-stretch — a clean C2
        replan), unlike the ~377 ms ``go_to_pose`` path that forced ``BUSY``.
        """
        response.planned_duration_s = 0.0
        response.min_duration_s = 0.0
        if self._guard_frozen:                       # FIX 1 — refuse while latched
            response.accepted = False
            response.code = _GUARD_LATCHED
            response.message = self._guard_frozen_msg()
            self._last_rejection = response.message
            self.get_logger().error(response.message)
            return response
        if self._lane_frozen:
            response.accepted = False
            response.code = _GUARD_LATCHED
            response.message = self._lane_frozen_msg()
            self._last_rejection = response.message
            self.get_logger().error(response.message)
            return response
        if self._current_mode != _MOVE_MODE:
            response.accepted = False
            response.code = feas.WRONG_MODE
            response.message = (f"timed_target requires {_MOVE_MODE} mode "
                                f"(current mode '{self._current_mode}')")
            self._last_rejection = response.message
            self.get_logger().error(response.message)
            return response
        if not self._seeded:
            response.accepted = False
            response.code = feas.STALE_STATE
            response.message = 'not streaming/seeded — cannot plan a timed target'
            self._last_rejection = response.message
            self.get_logger().error(response.message)
            return response
        if not self._robot_state_fresh():
            response.accepted = False
            response.code = feas.STALE_STATE
            response.message = 'robot_state telemetry stale — cannot plan a timed target'
            self._last_rejection = response.message
            self.get_logger().error(response.message)
            return response
        try:
            target = self._pose_from_msg(request.pose)
        except Exception as e:  # noqa: BLE001 — malformed request
            response.accepted = False
            response.code = feas.UNREACHABLE
            response.message = f'malformed target pose: {e}'
            self._last_rejection = response.message
            self.get_logger().error(response.message)
            return response
        v = request.velocity_mm_s
        twist = np.array([float(v.x), float(v.y), float(v.z), 0.0, 0.0, 0.0])
        try:
            lead = float(request.lead_time_s)
        except Exception as e:  # noqa: BLE001 — malformed request
            response.accepted = False
            response.code = feas.UNREACHABLE
            response.message = f'malformed lead_time_s: {e}'
            self._last_rejection = response.message
            self.get_logger().error(response.message)
            return response
        if not np.isfinite(lead):
            response.accepted = False
            response.code = feas.UNREACHABLE
            response.message = (f'non-finite lead_time_s ({lead}) — the arrival '
                                f'lead must be a finite positive number of seconds')
            self._last_rejection = response.message
            self.get_logger().error(response.message)
            return response
        # Anchor the ABSOLUTE arrival at handler entry in the emitter's perf domain
        # (the handler runs synchronously, and _plan_and_install_timed / the emitter
        # both run on time.perf_counter() — same clock, no domain crossing). A
        # non-positive or too-tight lead flows into the single feasibility gate:
        # build_timed's lead floor rejects it loudly TOO_FAST with the genuinely
        # achievable min_duration_s (never a silent late arrival). Only NaN would
        # sail through the gate's floor/ceiling comparisons, hence the finite
        # guard above.
        arrival_perf = time.perf_counter() + lead
        hold_after = bool(request.hold_after)
        # hold_after=False makes the stored neutral constant a second, independent
        # EXTERNAL target inside the same planner call (C-LEVEL-1 ingest E6), so it
        # is corrected at use exactly as go_home's is. Correcting only go_home
        # would park the reach-out-and-return one-shot at plan-frame rx = 0 while
        # every other surface parks at gravity-level — the original defect, in a
        # latent path.
        accepted, code, message, planned, min_s = self._plan_and_install_timed(
            target, twist, arrival_perf, hold_after=hold_after, source='timed',
            neutral=(None if hold_after else self._corrected_neutral_pose()))
        response.accepted = accepted
        response.code = code
        response.message = (message + self._wire_state_suffix()
                            if accepted else message)
        response.planned_duration_s = planned
        response.min_duration_s = min_s
        return response

    # ═══════════════════════════════════════════════════════════
    # Unified 7-DoF cycle (plan Phase 4)
    # ═══════════════════════════════════════════════════════════
    #
    # ⚠ REVERSED 2026-09-14 (C2FF spec, owner-approved) — this used to say
    # "nothing here snaps to the emitter tick, deliberately" and the reasoning
    # was sound for LEG position alone: a CyclePlan's channels are
    # piecewise-cubic Hermites, so an off-knot sample only costs Hermite
    # interpolation error, not a discontinuity, and phase-locking would have
    # bought exactness at the cost of a second timing authority on the wire.
    #
    # It stopped being sound the moment the hand got a TORQUE feedforward
    # computed from the emitted curve's own acceleration
    # (``tau = K.J.2pi.a_cmd(t)``, firmware unit U2b): the owner's hard
    # requirement is HAND ACCELERATION C2 across every knot the wire ever
    # plays (except a declared stepped-release knot, C-HAND-5 in
    # motion/skills/INVARIANTS.md), and an off-knot sample breaks exactly that, not merely
    # position. The C2FF probe (scratchpad probe_hand_c2.md) measured why: the
    # PLAN itself is C2 to <= 8.5e-9 rev/s^2 at every knot and splice seam
    # (``install_segment`` seeds the cup acceleration exactly), but the STREAM
    # broke it — an arbitrary sub-knot phase sampled from two independent
    # per-frame Hermites gave 299-679 rev/s^2 acceleration steps at every 25
    # ms frame boundary, a torque discontinuity a J.alpha feedforward would
    # otherwise convert straight into a hand jerk. A phase-locked,
    # knot-aligned frame (``_emitter_loop``'s absolute grid, ``t0`` snapped
    # onto it — ``_snap_t0_to_grid``) reproduces the plan's own Hermite EXACTLY
    # at every knot, i.e. measured 0 instead of hundreds of rev/s^2. The
    # firmware still owns the leg-path safety authority and the 500 Hz
    # re-interpolation (unchanged); what changed is that the wire's OWN clock
    # (``t_origin_us``, scheduled play) now agrees with the plan's clock
    # instead of playing whatever phase UDP arrival happened to land on.

    def _commanded_hand_state(self, *, at_mono=None):
        """``(rev, rev_s)`` — the hand state the machine is being COMMANDED to, or
        ``(None, 0.0)`` when nothing is known.

        ``at_mono`` overrides the sample instant exactly as
        :meth:`_current_state`'s does, and for the same reason: the one caller
        that passes it seeds a window and must read every channel at one instant.

        Three sources, in this order, and the order is the whole content:

        1. **the ACTIVE PLAN, sampled now.** When a plan carrying a hand track is
           installed, that is by definition what the emitter is shipping — the same
           ``hand_at(tau)`` call the emitter itself makes. It is the only source
           that is correct at every instant rather than at tick boundaries;
        2. **``_last_hand_rev``** — the last rev the emitter actually put on the
           wire. One tick old at worst, and it is the honest answer in the window
           between a hand-carrying plan being installed and its first frame
           shipping;
        3. **the MEASURED axis-6 position.** With no hand track anywhere, the
           firmware is holding the hand wherever it physically is, so the encoder
           is the only truth there is.

        Getting (1) wrong is not academic: with a cycle plan streaming, sources (2)
        and (3) both lag it — (3) by the whole launch — and a continuity check
        against a lagging reference refuses a plan whose head is bit-identical to
        what is on the wire.

        **Sources (2) and (3) report velocity 0.0, always — never
        ``_latest_hand_vel_rps``.** Both describe a hand NOTHING is moving: the
        streamed lane is the only hand master (plan § 0), so with no
        hand-bearing plan installed the hand is at rest by definition, and the
        telemetry's own ``vel_estimate`` on a stationary axis is noise, not a
        seed. MEASURED (2026-09-27 R4 sitting-1 fact 6, bag
        ``2026-09-27_22-37-26``): a parked hand's ``vel_estimate`` read
        ``-0.0435`` rev/s, seeding a fresh REST whose plan dipped below the
        parked start at ``t = 0.006 s`` and refused ``HAND_STROKE`` — a REST
        the machine could plan cleanly from a truthful zero. Source (1) is
        unaffected: the active plan's own ``hand_at(tau)`` is exact at every
        instant it describes, moving or not.
        """
        with self._plan_lock:
            plan, t0 = self._stream_plan_locked()
        hand_at = getattr(plan, 'hand_at', None)
        if hand_at is not None and t0 is not None:
            now = time.perf_counter() if at_mono is None else float(at_mono)
            rev, vel = hand_at(now - t0)
            return float(rev), float(vel)
        # Sources (2) and (3): nothing is moving the hand, so it IS at rest —
        # `_latest_hand_vel_rps` here is telemetry noise on a stationary axis,
        # not a seed (2026-09-27 fact 6; see the docstring).
        if self._last_hand_rev is not None:
            return float(self._last_hand_rev), 0.0
        if self._latest_hand_rev is not None:
            return float(self._latest_hand_rev), 0.0
        return None, 0.0

    def _cycle_hand_reference(self):
        """The hand position a new plan must be continuous WITH, or None."""
        return self._commanded_hand_state()[0]

    def _live_cup_accel_mm_s2(self, at_mono: float):
        """``(acc_mm_s2, '')`` the RUNNING cycle commands at ``at_mono``, or
        ``(None, reason)``.

        The one honest source for a moving machine's cup acceleration, and there
        is exactly one: the active cycle's own cup track. ``CycleMeta.cup_plan``
        is the QP's solution in cup coordinates — the same object
        ``unified_cycle.replan_tail`` reads its splice state from, for the same
        stated reason ("the plan's own numbers, not a round trip through the
        platform, whose acceleration is not recoverable") — and
        ``CupCyclePlan.sample`` is its jerk-constant interpolation, exact at the
        knots and analytic between them. Nothing is differentiated and nothing is
        measured, which is the requirement ``CycleState``'s docstring states for
        this field.

        **Position and velocity are deliberately NOT overridden alongside it.**
        Both are recoverable from the pose the seed already carries — the inverse
        map for position, the analytic forward map for velocity — and MEASURED
        (2026-09-06, ``/tmp/probe_rep2d.py``, tau = 0.3005 s into a 1.4 s carry)
        the two position sources agree to **0.000000 mm**, so overriding them
        would buy nothing and would risk the opposite: knot 0's pose is what
        ``_install_continuity_ok`` compares against the live machine, and a cup
        position taken off a different interpolation than the pose is how that
        agreement gets lost. Acceleration is the one channel with no second
        source, which is why it is the one channel supplied.

        Four refusals, all fail-closed:

        * **no active cycle record** — a legacy ``go_to_pose``, a hold or a
          graceful stop is moving the machine. ``_install`` clears ``_cycle`` on
          every non-``CyclePlan`` install precisely so this is knowable;
        * **the record does not describe what is streaming** — the active plan is
          not the one the record holds, so its cup track is about some other
          motion;
        * **the record carries no cup track** (``cup_plan is None``) — only a plan
          built by ``plan_cycle`` / ``replan_tail`` / ``extend`` carries one;
        * **``tau`` lies inside a release's DETACH WINDOW.** This is the case that
          could be answered and is refused anyway, so it is the one that needs the
          argument — and the argument is not this node's, it is
          ``replan_tail``'s. A window that follows a release carries hard
          equalities at knots 1..``n_detach`` pinning the cup's acceleration
          DIRECTION, so the ball in flight gets no lateral shove off the lip, and
          ``replan_tail`` refuses any splice at ``k_s <= k_release + n_detach``
          for exactly that reason: re-solving those knots without their cone rows
          left **1.126 m/s² of off-axis specific force** where the original plan
          had 4.4e-16 (its own measurement, 2026-09-04), invisible to
          ``validate_cycle`` because the cup track stays perfectly smooth. A
          MODE_NEW seeded there faces the same fork with no better answer:
          ``post_release=False`` re-solves the surviving cone knots away — that
          defect exactly — while ``post_release=True`` extends a fresh cone from
          ``tau``, pinning the direction for up to ``n_detach`` knots MORE than
          the release earned, on a ball that has already cleared the lip. Neither
          is the plan the ball is flying under, so this refuses, mirroring the one
          function in the stack that has already faced the question rather than
          inventing a second rule for it.

          The wait is short and the refusal is loud: ``n_detach`` is 2, i.e.
          **50 ms**, and MEASURED (2026-09-06, ``/tmp/probe_detach_window.py``)
          the shipped chained LAUNCH+LANDING install carries exactly one mid-plan
          release, at 0.6000 s of a 2.0000 s window, so the refused band is
          **2.50 %** of it.

          (One wrinkle for whoever revisits this: ``post_release=True`` would also
          switch ``unified_cycle._start_tilt_for`` onto its ``detach_axis``
          branch, pinning knot 0 to the tilt at the RELEASE rather than the tilt
          the machine holds at ``tau``. That is a real change and NOT what forces
          the refusal above — MEASURED 2026-09-06 on a 2.74°-aimed shipped throw
          it is 0.000083–0.000608 rad across the window, i.e. 0.0002–0.0016 rev of
          leg drift against the install guard's 0.06 bound, so it would pass. It
          would simply stop knot 0 being the machine EXACTLY, which is the pin
          that landed today.)
        """
        # I-INSTALL-1 reachability (audit 2026-10-16): this reads the HEAD view, so
        # tau < 0 while a handoff is pending. Unreachable: only a fresh REST seeds
        # here moving, and no compiler dispatches one between THROW 0's install and
        # its t0 (a CATCH splices; the closing REST waits two rest tails past touch-down).
        with self._plan_lock:
            active, t0 = self._active_plan, self._plan_t0
        record = self._cycle
        if record is None:
            return None, ('no unified cycle is active, so this node holds no cup '
                          'track to read the boundary condition from')
        plan, meta, _record_t0 = record
        if plan is not active or t0 is None:
            return None, ('the active plan is not the cycle this node holds, so '
                          'its cup track describes a different motion')
        cup = getattr(meta, 'cup_plan', None)
        if cup is None:
            return None, ('the active cycle carries no cup track (kind %r) — only '
                          'a plan built by plan_cycle/extend/splice_at does'
                          % (getattr(meta, 'kind', '?'),))
        # `t0` is the ACTIVE PLAN's origin rather than the record's third element,
        # because that is the clock `_current_state` samples the pose on: reading
        # the two on different origins is the same same-origin defect this method
        # exists to close, one level up.
        tau = float(at_mono) - float(t0)
        dt = float(meta.dt)
        n_detach = int(uc.build_cup_config().n_detach)
        for mark in getattr(meta, 'releases', ()):
            t_rel = float(mark.t_s)
            if t_rel <= tau <= t_rel + n_detach * dt:
                return None, (
                    'tau %.4f s is inside the detach window (%.4f, %.4f] s of the '
                    'release this cycle makes at %.4f s — knot 0 would have to '
                    'claim a ball at the cup lip AND hold the release tilt the '
                    'schedule has already left, which the install guard refuses; '
                    'wait %.1f ms for the cone to clear'
                    % (tau, t_rel, t_rel + n_detach * dt, t_rel,
                       1000.0 * (t_rel + n_detach * dt - tau)))
        _pos, _vel, acc = cup.sample(tau)
        return np.asarray(acc, dtype=float) * 1000.0, ''

    def _hold_change_blocker(self) -> str:
        """'' when ``pre_release_hold_s`` may change, else the reason it may not:
        an install solve is in flight, or a cycle plan is still playing (the
        goal's segments are installed/streaming).  Between goals the last plan
        has run out, so both are false."""
        if self._solves_in_flight > 0:
            return 'a segment solve is in flight'
        with self._plan_lock:
            plan, t0 = self._active_plan, self._plan_t0
        if (isinstance(plan, CyclePlan) and t0 is not None
                and plan.total_duration - (time.perf_counter() - t0) > 0.0):
            return 'a goal is active (cycle plan still streaming)'
        return ''

    @staticmethod
    def _release_acc_step_value(value):
        """``value`` as the release shape's bool, else ``None``. A launch
        override can arrive as the string ``'true'``/``'false'``."""
        if isinstance(value, bool):
            return value
        if isinstance(value, str) and value.strip().lower() in ('true', 'false'):
            return value.strip().lower() == 'true'
        return None

    def _apply_release_acc_step_param(self, value):
        """Validate + apply a live ``release_acc_step`` (C-HAND-5's release
        shape). Refused while a goal is active or a solve is in flight
        (:meth:`_hold_change_blocker`, the hold's own fence): a release's
        launch rows and its brake tail must be planned with one shape, and the
        executor refuses a splice that would mix them
        (``executor.release_shape_splice_refusal``). ``None`` when applied,
        else the refusal."""
        step = self._release_acc_step_value(value)
        if step is None:
            return SetParametersResult(
                successful=False,
                reason='release_acc_step must be a bool, got %r' % (value,))
        if step != self._segment_cfg.release_acc_step:
            blocker = self._hold_change_blocker()
            if blocker:
                self.get_logger().warning(
                    'REFUSED release_acc_step=%s: %s (set it between goals)'
                    % (step, blocker))
                return SetParametersResult(
                    successful=False,
                    reason='release_acc_step cannot change while %s; '
                           'set it between goals' % blocker)
        self._segment_cfg = dataclasses.replace(
            self._segment_cfg, release_acc_step=step)
        self.get_logger().info(
            'segment config: release_acc_step=%s (%s release; live set; '
            'applies from the next install)'
            % (step, 'stepped' if step else 'continuous'))
        return None

    def _on_set_parameters(self, params):
        """Validate + apply a live ``pre_release_hold_s`` (range [0, 0.25] s,
        the same fence as startup); an invalid value is REFUSED and the old
        one kept. ``level_trim_deg`` is handled by ``_apply_level_trim_param``
        — ALWAYS accepted at the rclpy layer (``successful=True``), unlike
        ``pre_release_hold_s`` above: an out-of-range trim substitutes
        ``(0.0, 0.0)`` internally rather than rejecting the set, so
        ``ros2 param set`` always reports what the node actually did with it,
        never a bounce back to a stale value it only looks like it kept.
        Every other parameter passes through unchanged."""
        for param in params:
            if param.name == 'level_trim_deg':
                self._apply_level_trim_param(param.value)
                continue
            if param.name == 'release_acc_step':
                refused = self._apply_release_acc_step_param(param.value)
                if refused is not None:
                    return refused
                continue
            if param.name != 'pre_release_hold_s':
                continue
            try:
                hold_s = float(param.value)
            except (TypeError, ValueError):
                return SetParametersResult(
                    successful=False,
                    reason='pre_release_hold_s must be a number, got %r'
                           % (param.value,))
            if not 0.0 <= hold_s <= 0.25:
                return SetParametersResult(
                    successful=False,
                    reason='pre_release_hold_s must be in [0, 0.25] s, got %r'
                           % (hold_s,))
            if hold_s != self._segment_cfg.pre_release_hold_s:
                blocker = self._hold_change_blocker()
                if blocker:
                    self.get_logger().warning(
                        'REFUSED pre_release_hold_s=%.3f s: %s (set it '
                        'between goals)' % (hold_s, blocker))
                    return SetParametersResult(
                        successful=False,
                        reason='pre_release_hold_s cannot change while %s; '
                               'set it between goals' % blocker)
            self._segment_cfg = dataclasses.replace(
                self._segment_cfg, pre_release_hold_s=hold_s)
            self.get_logger().info(
                'segment config: pre_release_hold_s=%.3f s, post_release_hold_s='
                '%.3f s, planner_mode default=%s (live set; applies from the '
                'next install)'
                % (self._segment_cfg.pre_release_hold_s,
                   self._segment_cfg.post_release_hold_s,
                   self._segment_cfg.planner_mode))
        return SetParametersResult(successful=True)

    def _cycle_start_state(self, kind: str):
        """``(CycleState, '', '')`` a NEW window is planned FROM, else
        ``(None, code, reason)``.

        **The invariant: knot 0 IS the machine, in every channel, at ONE instant —
        and every channel of it is SAMPLED, never defaulted.** Position, velocity
        and acceleration come from ``_current_state()`` — the ACTIVE PLAN, i.e.
        what the machine is being commanded to do, not what the encoders say it
        did. That is the same seed every other install path on this node uses and
        it is what makes the install continuous: a measured seed would fold the
        tracking error into the plan's first knot and then ask the legs to jump
        back onto it. The hand half is the commanded-else-measured reference
        above. All three reads take the SAME captured ``perf_counter()``, because
        a seed whose channels are read at three different instants describes no
        machine at any of them.

        A LAUNCH is built through ``CycleState.at_rest``, which supplies the cup
        position, velocity and acceleration EXACTLY (zeros) rather than routing
        them through the forward map — the QP's detach-cone rows treat the
        supplied acceleration as exact, and feeding a finite-differenced one into
        them puts noise straight into the one constraint the ball's trajectory
        depends on.

        **The MOVING branch used to fabricate free fall, and that is the defect
        this method now closes.** Until 2026-09-06 a post-release KIND planned
        over a MOVING machine was handed ``post_release=True`` with
        ``cup_accel_mm_s2=None``, so ``CycleState.to_cup_state`` supplied the
        free-fall ``g`` as the EXACT start-of-window equality — a claim that is
        true only just after a release and false at every other instant of a live
        carry. MEASURED (2026-09-06, ``/tmp/probe_rep2d.py``, a second
        ``KIND_SETTLE`` seeded 0.3005 s into a running one; banking on, sitting
        limits 250/3000/150000; hand +0.009749 rev at +0.259948 rev/s, platform
        7.1193 mm/s):

        * the running cycle's OWN cup acceleration there is
          ``[18.447, -0.000, 20.994] mm/s^2`` (|a| = 27.9). The fabricated ``g``
          is ``[0, 0, -9806]`` — **351x larger and pointing the other way**;
        * with the fabrication, knot 1 - knot 0 = **-4.44e-9 rev** while the knot
          velocities run **+0.2599 -> +3.3556 rev/s**: a head whose position does
          not move while its velocity quadruples, so the firmware's Hermite dips
          **-0.011960 rev** (0.378 mm of slider) BELOW knot 0 and ``validate_cycle``
          refuses ``HAND_STROKE`` (-0.002 rev, below the floor). The whole carry is
          lost;
        * with the sampled acceleration, knot 1 - knot 0 = **+6.6598e-3 rev**
          (~v0.dt), the dip is **0.000000 rev**, and the plan is ACCEPTED;
        * and the fabrication cost the TILT PIN too, silently:
          ``unified_cycle._start_tilt_for`` returns ``None`` for a
          ``post_release=True`` state with no ``detach_axis``, so knot 0 was left
          to the banking smoother — **0.001335 rad** of knot-0 tilt against the
          live pose and **0.003753 rev** of leg drift at the install gate, where
          the honest state measures 0.000000 on both.

        So the moving branch now samples the running cycle's cup track for the one
        channel that has no second source (:meth:`_live_cup_accel_mm_s2`, which
        also states the four cases it refuses), and takes ``post_release=False``
        — the same claim ``replan_tail`` makes for a mid-plan splice: no ball
        leaves the cup mid-carry. With no cup track to sample there is nothing
        honest to say, so the request is refused :data:`_IN_MOTION` naming the
        speeds; ``pose_accel`` is carried on the state but ``to_cup_state`` never
        reads it, and differentiating a pose to invent the number is exactly what
        the exact-override fields exist to prevent.

        A rest-KIND (LAUNCH) over a moving machine is refused as it always was.

        **THE LEVELLING FRAME IS BUILT HERE — contract row E8**
        (``ros_ws/docs/levelling_frame.md``, added 2026-09-06). Every other
        surface in this node corrects a pose *coming in*; a cycle has no pose
        coming in at all — it has a GOAL in gravity-referenced space and a SEED
        in the commanded plan frame — so the correction cannot be applied to a
        request here. What this method does instead is **build** it, exactly as
        an ingest does, and hand it to the planner on the state; the single
        application happens in ``unified_cycle._realize``, on the tilt series,
        before ``decompose``.

        **Once per cycle, keyed on the seed's x/y.** The C-LEVEL-2 residual is a
        function of position and the correction never touches position, so the
        commanded seed's x/y ARE the intent x/y — the same lookup key every
        ingest uses. Re-evaluating per knot is forbidden by C-LEVEL-2 §
        "Evaluation happens at ingest, per target", and re-evaluating per window
        would make a chained pair disagree about the frame at its seam by the
        map gradient; :func:`unified_cycle.release_state_from_meta` carries this
        one across instead.
        """
        # ONE instant, every channel. See `_current_state`'s `at_mono`.
        seed_mono = time.perf_counter()
        pose, twist, accel = self._current_state(at_mono=seed_mono)
        # Row E8 — BUILD (never apply: see the docstring). `_active_tilt_map()`
        # and not `self._tilt_map`, because the accessor is the dormancy gate: an
        # unlevelled node composes no residual, and passing the raw map here
        # would re-create the unlevelled residual-only composition at exactly
        # this new surface.
        # I-LEVEL-3: the frame's SOURCE, built beside it from the same reads
        # and carried wherever the matrix is copied, so a held Catch can tell
        # map travel (same source, inherit the record's frame) from a
        # re-level, a `level_trim_deg` change or a map reload (a new source,
        # keep this frame) by equality, never by size.
        active_map = self._active_tilt_map()
        try:
            correction = levelling.correction_for_pose(
                self._gravity_offset, active_map, pose)
        except tilt_map.TiltMapError as exc:
            correction = self._tilt_map_degraded('E8 cycle seed pose', exc)
            active_map = None            # the fallback is offset-only
        source = (float(self._gravity_offset[0]),
                  float(self._gravity_offset[1]),
                  '' if active_map is None else str(active_map.version))
        # The RATE half of the same commanded-else-measured rule, and it is the
        # load-bearing half of the rest check below: a unified LAUNCH moves the
        # SLIDER ALONE under the z = 170 pin, so mid-launch the platform twist is
        # ~zero and the hand rate is the only witness that the machine is moving at
        # all. Reading the measured rate instead would let a launch be planned over
        # a live launch whenever telemetry happened to sample near a turning point.
        hand_rev, hand_vel = self._commanded_hand_state(at_mono=seed_mono)
        if hand_rev is None:
            return None, feas.STALE_STATE, (
                'no hand position known (neither commanded nor measured '
                'on robot_state axis %d)' % (_HAND_AXIS,))
        _has_throw, _has_catch, post_release = uc._KIND_SHAPE[kind]
        # ── The rest predicate, computed ONCE for both branches ─────────────
        # `CycleState.at_rest` supplies zero cup velocity and zero cup
        # acceleration as EXACT values — that is its whole purpose, because
        # the QP's detach-cone rows treat the supplied acceleration as exact.
        # Called while the machine is actually moving it fabricates a
        # boundary condition that is simply false, and the resulting plan's
        # first knot carries zero velocity against a live one. The install
        # guard would not catch it: it compares POSITIONS, and a position can
        # match to the micron across a velocity step. So the claim is checked
        # here, at the one place that makes it.
        #
        # THE BOUND IS A THOUSANDTH OF THE COMMANDED VELOCITY LIMIT, on each of
        # the three channels a window is planned from — and it is scaled off the
        # LIVE sitting limits, so a session that lowers its ceiling tightens the
        # stopped-detector with it. `max_step_rev` is a PUMP SAFETY CEILING (the
        # largest per-knot |Δu0| the firmware will accept), not a stopped-
        # detector: read as a speed it is 841 mm/s here, above the 250 mm/s a
        # unified sitting actually commands, so a predicate built on it could
        # never fire and `at_rest` was true at every platform speed the machine
        # can reach. The angular term is the same thousandth carried to the rim
        # through the platform radius, so a tilt rate counts as motion at the
        # linear speed it produces there; without it a pure rotation — which the
        # banked carry is made of — reads as stopped no matter how fast it spins.
        lin = float(np.max(np.abs(np.asarray(twist, dtype=float)[:3])))
        ang = float(np.max(np.abs(np.asarray(twist, dtype=float)[3:])))
        rest_bound = 1e-3 * self._limits.leg_vel_mmps
        ang_bound = rest_bound / float(self._geom.plat_radius_mm)
        hand_bound = 1e-3 * self._limits.hand_vel_limit_rps
        at_rest = bool(lin <= rest_bound and ang <= ang_bound
                       and abs(hand_vel) <= hand_bound)
        # ── THE HAND SEED IS RECONCILED AGAINST THE ENCODER ────────────
        # GATED ON `at_rest`, NOT ON THE BRANCH BELOW, and that placement is
        # load-bearing: `_KIND_SHAPE[SETTLE]` carries `post_release=True`, so
        # the skill stack's own REST (the opening floor lift — the ONE window
        # the 2026-09-16 refusals were blocking) takes the SECOND branch, not
        # the `not post_release` one. Sitting the check in the rest branch
        # would have reconciled LAUNCH and nothing else.
        # Knot 0 of a fresh-origin window has to BE the machine, and on
        # the hand channel the commanded reference above can be a stale
        # BELIEF rather than a state: sources (2) and (3) of
        # `_commanded_hand_state` are honest, but source (1) — a plan's
        # own `hand_at(tau)` — keeps reporting a FINISHED plan's terminal
        # hold for as long as that plan stays installed, and anything
        # that moves the hand WITHOUT going through this node's emitter
        # (the ACTIVATE park, the bridge's recovery slew) leaves that
        # hold behind as fiction.
        #
        # MEASURED (2026-09-16, bag `2026-09-16_14-16-38`, launch log
        # `temp/logs/launch_r2gate_20260916_1416.log`): an attempt ended
        # `SPLICE_TOO_LATE` and installed a hold at +0.5639 rev; ACTIVATE
        # then re-parked the hand and `/hand_telemetry` read
        # `pos_meas = +0.0001` against `pos_cmd = +0.5639` for the rest
        # of the sitting. Nine consecutive schedules were refused at
        # skill 0 by the ladder row that has since been retired — and had
        # they NOT been, every one of them would have been planned from a
        # hand seed 0.56 rev above the hand.
        #
        # So the disagreement is resolved HERE, in the one direction that
        # is defensible: the encoder is a measurement and the hold is a
        # belief, so at rest the encoder wins. This runs ONLY on the rest
        # branch — with the machine moving, source (1) is exact at every
        # instant and the measurement is the one that lags (whole-launch
        # lag; see `_commanded_hand_state`'s own note), so reconciling
        # there would fold the tracking error into knot 0, which is the
        # defect that method exists to avoid.
        #
        # THE REST THEN CARRIES THE HAND HOME. It is not a correction the
        # planner has to absorb: a REST is a SETTLE aimed at
        # `SETTLE_CUP_Z_MM`, so whatever rev the reconciled seed carries,
        # the window plans the hand from there to the settle clamp
        # (0.3071 rev). MEASURED (2026-09-16, probe, R3 sitting limits
        # 300/5000/200000 mm + hand 3500 rev/s^2, the schedule's own
        # 1.5 s `FLOOR_LIFT_S` opening REST to P1): CLEAN from every seed
        # in the stroke — 0.0001 rev at 0.31 rev/s peak, 0.5639 at 0.26,
        # 2.0 at 1.72, 8.0 at 7.82, 9.9 at 9.76 — all three orders under
        # the 200 rev/s session ceiling, so no seed needs the window
        # stretched and none is refused.
        #
        # THE OUTER BOUND IS `_install_continuity_ok`, DELIBERATELY LEFT
        # ALONE: it compares the installed plan's knot 0 against
        # `_commanded_hand_state` at a 1.0 rev bound (a quarter of the
        # margin-discounted pump gate, half the firmware's
        # MAX_LEAD_HAND_REV). A reconciliation inside that bound installs;
        # one beyond it is refused STALE_STATE — correctly, because
        # stepping the wire's hand command by more than a rev in one knot
        # is within a factor of 2.5 of the MAX_DEVIATION_HAND_REV E-STOP
        # band, and a commanded/measured disagreement that large on a
        # stationary hand is a machine fault, not a stale echo. The two
        # real cases both sit inside it (0.564 rev here; 0.761 rev at the
        # 2026-09-13 L2).
        meas = self._latest_hand_rev
        if at_rest and meas is not None and self._robot_state_fresh():
            delta = abs(float(hand_rev) - float(meas))
            if delta > _SEED_HAND_RECONCILE_TOL_REV:
                self.get_logger().warning(
                    'HAND SEED RECONCILED for %s: commanded %.4f rev vs '
                    'MEASURED %.4f rev (|Δ| %.4f > %.4f) — seeding knot 0 '
                    'from the ENCODER. The machine is at rest, so the '
                    'commanded value is a belief (a finished plan\'s '
                    'terminal hold, or a park that never went through '
                    'this emitter) and the encoder is a measurement; the '
                    'window carries the hand from there to its settle '
                    'site.'
                    % (kind, float(hand_rev), float(meas), delta,
                       _SEED_HAND_RECONCILE_TOL_REV))
                hand_rev = float(meas)
        # WHICH BRANCH SEEDED THE WINDOW, on the console, every time. The two
        # branches hand the QP different boundary conditions (exact zeros vs the
        # running cycle's own sampled cup acceleration), the choice is invisible
        # in the plan that comes out, and the sitting-one lesson is that a bench
        # reading needs its preconditions recorded next to it rather than
        # inferred afterwards.
        self.get_logger().debug(
            'cycle seed for %s: %s (platform %.4f mm/s, %.5f rad/s, '
            'hand %.4f rev/s)'
            % (kind, 'AT REST' if at_rest else 'IN MOTION',
               lin, ang, hand_vel))
        if not post_release:
            # ── `at_rest` DECLARES rest; this VERIFIES it ──────────────────
            if not at_rest:
                return None, feas.STALE_STATE, (
                    'kind %r starts from REST but the machine is moving '
                    '(platform %.4f mm/s > %.4f, %.5f rad/s > %.5f, '
                    'hand %.4f rev/s > %.4f) — chain from the previous window '
                    'with EXTEND instead of planning a launch over a live plan'
                    % (kind, lin, rest_bound, ang, ang_bound,
                       abs(hand_vel), hand_bound))
            return uc.CycleState.at_rest(
                pose, hand_rev, levelling_correction=correction,
                levelling_source=source), '', ''
        # ── THE FREE-FALL FALLBACK IS A LIE EVERYWHERE MODE_NEW REACHES ─────
        # `to_cup_state` defaults a post-release window's cup acceleration to
        # `g` — right for the case it was written for (a CHAIN from a release,
        # where `release_state_from_meta` hands over the exact `g` the finished
        # window's terminal equality pinned, or the mark's brake seed at a
        # stepped release (C-HAND-5), ball in the air, cup following it),
        # and false for a post-release KIND planned at MODE_NEW off a terminal
        # hold (no ball in the air and the cup not accelerating at all) — and
        # false again mid-carry, where the cup IS accelerating but at 27.9 mm/s^2
        # rather than at 9806.
        #
        # It is not cosmetic. MEASURED (2026-09-05, probe, 60 mm lateral
        # `KIND_SETTLE`, 1.4 s, banking on, sitting limits 250/3000/150000):
        # with the `g` fallback the QP is handed free fall as a HARD boundary
        # condition, so knot 0 carries cup a_z = -9.806 m/s^2 — apparent gravity
        # in the cup EXACTLY ZERO for one 25 ms knot, i.e. the seated ball goes
        # weightless — knot 1 reverses to +19.61 m/s^2 (2 g up), and the cup
        # arcs 75.4 mm UPWARD over a move that is purely lateral (hand 0.316 ->
        # 2.70 rev, 75 mm of slider spent on nothing). Supplying the zero the
        # machine is actually doing plans the same goal FLAT: a_z == 0 at every
        # knot, 0.0 mm of z excursion. Nothing downstream refuses either one —
        # `validate_cycle` passes both — so the guard against this is here or
        # nowhere, and the rung whose whole pass criterion is "no visible ball
        # disturbance" (T-H5/UH-3) is the first caller.
        #
        # The predicate is the SAME one the branch above already trusts to
        # declare EXACT zero acceleration through `CycleState.at_rest`, so this
        # asserts nothing new about the machine — it just stops the two branches
        # describing the same stationary robot two different ways.
        #
        # AND `post_release` FOLLOWS, for the same reason. `post_release` is not a
        # property of the KIND, it is the claim "a ball left this cup at the
        # window start", and that claim is false off a terminal hold. Asserting
        # it anyway makes `cup_cycle` assemble the detach-cone equalities against
        # knots 1..n_detach, which pin the acceleration DIRECTION for a ball that
        # does not exist: MEASURED (2026-09-05, probe, the same 60 mm lateral
        # SETTLE at 689.6 mm) knots 0..3 of cup a_x came out
        # [0, 0, 0, 0.2013] m/s^2 with the rows against [0, 0.1870, 0.1801,
        # 0.1732] without them — 50 ms of forbidden lateral acceleration at the
        # start of a purely lateral carry, which is exactly what
        # `cup_cycle.CupState`'s docstring says the rows must not be used for.
        #
        # It is false MID-CARRY too, which is what changed on 2026-09-06. A NEW
        # window planned over a LIVE cycle starts in the middle of that cycle's
        # motion, not just after a release: `replan_tail` makes exactly this call
        # for its own splice state ("no ball leaves the cup mid-carry, so there is
        # no detach cone to honour there") and this mirrors it rather than keeping
        # a second, contradictory rule. The one instant where the claim WOULD be
        # true — inside a release's detach window — is refused by
        # `_live_cup_accel_mm_s2` instead of asserted, because seeding it honestly
        # also needs the release's tilt on knot 0 and the machine has already left
        # that tilt; the argument and the 50 ms / 2.50 % cost are recorded there.
        #
        # ── THE BOUNDARY CONDITION IS SAMPLED, NEVER DEFAULTED ──────────────
        # At rest the answer is EXACT zeros. Moving, it is the running cycle's own
        # cup track read at the same instant as the pose. There is no third case:
        # with no track to read, this refuses rather than letting `to_cup_state`
        # default to `g` (351x the real number and the wrong sign — see the
        # method docstring for what that costs).
        if at_rest:
            cup_accel = np.zeros(3)
        else:
            cup_accel, why = self._live_cup_accel_mm_s2(seed_mono)
            if cup_accel is None:
                return None, _IN_MOTION, (
                    'kind %r needs an EXACT cup acceleration and the machine is '
                    'moving (platform %.4f mm/s, %.5f rad/s, hand %.4f rev/s): '
                    '%s — come to rest, or chain from the running window with '
                    'EXTEND' % (kind, lin, ang, hand_vel, why))
        return uc.CycleState(
            pose=np.asarray(pose, dtype=float),
            pose_vel=np.asarray(twist, dtype=float),
            pose_accel=np.asarray(accel, dtype=float),
            hand_rev=hand_rev, hand_vel_rps=hand_vel,
            detach_axis=None, post_release=False,
            cup_accel_mm_s2=cup_accel,
            levelling_correction=correction,
            levelling_source=source), '', ''

    def _hold_superseded(self, epoch0) -> bool:
        """True when a ``trajectory/hold`` has landed since ``epoch0`` was taken.

        Read under ``_plan_lock`` so it cannot see a half-written bump. This is
        the check that produces a GOOD MESSAGE; the authoritative one is
        ``_install``'s ``require_epoch``, which runs under the same lock
        acquisition as the install and therefore closes the race this one only
        narrows.

        Both exist on purpose. Ordered BEFORE the continuity check, because after
        a hold the continuity check often refuses too — and ``STALE_STATE`` reads
        as "the machine moved, retry", which is exactly the wrong instruction
        here: retrying re-arms the throw the operator just cancelled.
        ``SUPERSEDED_BY_HOLD`` says who won and that the answer will not change.
        """
        with self._plan_lock:
            return self._install_epoch != epoch0

    # ═══════════════════════════════════════════════════════════
    # trajectory/install_segment (skill-stack R2, Unit D2)
    # ═══════════════════════════════════════════════════════════

    #: ``InstallSegment.Request.KIND_*`` -> ``jugglebot.motion.skills.segments``
    #: kind string, in wire-constant order (0, 1, 2). Built once at import time
    #: from the srv's own constant NAMES rather than restated as bare ints, so a
    #: renumbering of one side is a KeyError here instead of a silent mismatch.
    _SEGMENT_KINDS = (sk_seg.THROW, sk_seg.CATCH, sk_seg.REST,
                      sk_magazine.MAGAZINE)

    def _reject_segment(self, response, code: str, message: str, t_wall: float,
                        timing: str = ''):
        """Fill ``response`` with a refusal. The ACTIVE PLAN IS UNTOUCHED.

        The exact twin of ``_reject_cycle`` for the segment service — see that
        method's docstring for why a refusal never leaves partial state.

        ``timing`` (2026-10-14, :meth:`_refusal_timing`) rides on the same
        DEBUG line for a refusal that happened AFTER a solve was sent: before
        it, a refused solve's duration, the wire knot and the deadline were
        invisible in the log, and sitting 8's 0.23-0.26 s request-to-refusal
        was misread as the solve time.
        """
        response.accepted = False
        response.code = str(code)
        response.message = str(message)
        response.plan_wall_ms = (time.perf_counter() - t_wall) * 1e3
        self._cycle_plan_wall_ms = response.plan_wall_ms
        self._last_rejection = str(message)
        # skill_node, the only caller, reports every refusal it gets -- as a
        # refused re-aim on its throw line, or as the attempt's END line --
        # so this is the record's copy, not a second screen line.
        # The live release shape rides on the log line, NOT in `message`:
        # skill_node parses refusal messages (endswith / startswith / binding).
        # An operator in the continuous arm reads it here to see a nomination
        # planned with the step was refused (FEAT-77).
        self.get_logger().debug('install_segment refused: %s%s release_acc_step=%s'
                                % (message,
                                   (' [%s]' % (timing,)) if timing else '',
                                   bool(self._segment_cfg.release_acc_step)))
        return response

    @staticmethod
    def _refusal_timing(check: str, reply, t_wall: float, deadline_s: float,
                        record, splice_k, fresh: bool) -> str:
        """One-line timing of a post-solve refusal, for the DEBUG log.

        ``check`` names which test refused: ``node-wait`` (no reply by
        ``deadline_s``), ``transit`` (the node's re-check of the executor's
        arithmetic at its own clock), ``worker:<code>`` (the executor's verdict
        in the worker, the lateness test included).  Times are ms after
        ``t_wall`` (service entry).  ``k_wire`` is the executor's
        ``floor((t - t0)/dt) + WIRE_READ_KNOTS``, at the worker's
        ``reply.t_inst_s`` (``t_inst``; absent when the worker never answered
        or for the in-process double) and at the node's clock now; ``k_s`` is
        the splice knot (the pre-solve
        ``splice_knot_for`` value when the reply carries none).
        """
        now = time.perf_counter()
        t_inst = float(getattr(reply, 't_inst_s', math.inf))
        solve_s = float(getattr(reply, 'solve_s', 0.0))
        parts = ['check=%s' % (check,),
                 ('solve n/a (no reply)' if check == 'node-wait'
                  else 'solve %.1f ms%s' % (solve_s * 1e3,
                                            _solve_cpu_suffix(reply))),
                 'plan %.1f ms' % ((now - t_wall) * 1e3,),
                 ('t_inst +%.1f ms' % ((t_inst - t_wall) * 1e3,)
                  if math.isfinite(t_inst) else 't_inst n/a'),
                 'deadline +%.1f ms' % ((deadline_s - t_wall) * 1e3,)]
        if record is not None and not fresh:
            dt = float(record.plan.dt)

            def _k_wire(t):
                return (int(math.floor((t - float(record.t0_s)) / dt))
                        + sk_exec.WIRE_READ_KNOTS)
            parts.append('k_s %s' % ('?' if splice_k is None else int(splice_k)))
            if math.isfinite(t_inst):
                parts.append('k_wire@worker %d' % (_k_wire(t_inst),))
            parts.append('k_wire@node %d' % (_k_wire(now),))
            if splice_k is not None:
                parts.append('cliff +%.1f ms' % (
                    (sk_exec.splice_cliff_s(record, splice_k) - t_wall) * 1e3,))
        elif fresh:
            parts.append('fresh origin')
        return ', '.join(parts)

    def _segment_terminal_from_request(self, kind: str, request, t_event_perf: float,
                                       t_release_perf: float = 0.0):
        """``InstallSegment.Request`` + the converted event instant(s) -> a
        ``sk_seg.*Terminal``, carrying the event time(s) as ABSOLUTE instants on
        the perf clock (``sk_exec.install_segment`` converts them to the segment
        clock exactly once — see that function's ``_event_abs_s`` docstring).

        ``t_release_perf`` is the SAME ROS->perf crossing applied to
        ``request.t_release_s``; ``0.0`` means the CATCH carries no throw
        (``request.t_release_s <= 0.0``, the wire's own sentinel).

        ``hold_tilt_rad`` / ``rest_tilt_rad`` (R4 reload, Unit U3) decode
        through :func:`_wire_tilt`, whose NaN sentinel is chosen over the
        brief's literal "zeros = none" because a REST's own ``(0.0, 0.0)``
        is NOT the same fact as "no tilt given": ``unified_cycle.
        _realize_tilted`` branches on ``goals.rest_tilt is None`` to pick
        ``rest_slew`` (True = the smoothstep U2 built for the pre-tilt/decay
        transitions; False = the legacy zero-banking ramp, which U2's own
        probe measured REFUSING ``LIMIT_VEL`` 574.9 mm/s > 250.0 for exactly
        this transition, ``handoff_U2.md`` "Fail-before / pass-after"). A
        zero-sentinel would silently collapse the DECAY REST's explicit
        level target onto the branch already proven to refuse it.

        ``receive_tilt_rad`` (R5, 2026-10-02) decodes the same way onto
        ``CatchTerminal.receive_tilt`` -- added after the field was found
        NOT wire-plumbed (encoded nowhere, decoded nowhere), so every live
        BB-fed columns feed catch planned with ``receive_tilt=None`` and
        refused ``LIMIT_VEL`` on the 2026-10-02 sitting even though the
        offline pre-throw check and the sim gate, which both plan with the
        executor's own terminal in-process, passed. Mutually exclusive with
        ``hold_tilt_rad`` (``schedule.Skill.__post_init__`` validates)."""
        if kind == sk_seg.THROW:
            return sk_seg.ThrowTerminal(
                site_mm=np.asarray(request.site_mm, dtype=float),
                target_mm=np.asarray(request.target_mm, dtype=float),
                flight_s=float(request.flight_s),
                t_release_s=float(t_event_perf))
        if kind == sk_magazine.MAGAZINE:
            return sk_magazine.MagazineTerminal(
                target_mm=np.asarray(request.target_mm, dtype=float),
                flight_s=float(request.flight_s),
                t_release_s=float(t_event_perf),
                release_site_mm=np.asarray(request.site_mm, dtype=float),
                rest_site_mm=np.asarray(request.rest_site_mm, dtype=float))
        if kind == sk_seg.CATCH:
            then_throw = None
            if t_release_perf > 0.0:
                then_throw = sk_seg.ThrowAfterCatch(
                    t_release_s=float(t_release_perf),
                    site_mm=np.asarray(request.release_site_mm, dtype=float),
                    target_mm=np.asarray(request.target_mm, dtype=float),
                    flight_s=float(request.flight_s))
            return sk_seg.CatchTerminal(
                landing_mm=np.asarray(request.site_mm, dtype=float),
                landing_vel_mm_s=np.asarray(request.landing_vel_mm_s, dtype=float),
                t_land_s=float(t_event_perf),
                rest_site_mm=np.asarray(request.rest_site_mm, dtype=float),
                then_throw=then_throw,
                hold_tilt=_wire_tilt(request.hold_tilt_rad,
                                     request.hold_tilt_set),
                receive_tilt=_wire_tilt(request.receive_tilt_rad,
                                        request.receive_tilt_set),
                fixed_tilt=_wire_tilt(
                    getattr(request, 'fixed_tilt_rad', (0.0, 0.0)),
                    getattr(request, 'fixed_tilt_set', False)),
                banking_scale=_wire_banking_scale(request))
        terminal = sk_seg.RestTerminal(
            rest_site_mm=np.asarray(request.rest_site_mm, dtype=float),
            t_rest_s=float(t_event_perf),
            tilt=_wire_tilt(request.rest_tilt_rad, request.rest_tilt_set))
        if not bool(getattr(request, 'rest_frame_at_site', False)):
            return terminal
        # I-LEVEL-4: a human_catch REST is levelled at the Site it ends at.
        return dataclasses.replace(terminal, frame_at_site=True,
                                   site_frame=self._rest_site_frame(terminal))

    def _rest_site_frame(self, terminal):
        """``(levelling_correction, levelling_source)`` looked up at the
        platform x/y ``terminal`` (a REST) ends at: I-LEVEL-4, built beside
        row E8 from the SAME reads as :meth:`_cycle_start_state` (the
        effective gravity offset, ``_active_tilt_map()``, the same source
        token), so a held Catch seeded on this REST's terminal inherits a
        frame equal to a fresh lookup there.

        The key is ``executor.rest_site_key_xy`` (the rest Site through the
        Cup lever at the end attitude), and it depends on the frame only
        through that lever (``arm`` x the frame: under a millimetre), so the
        key and the lookup are iterated from the mechanical frame three times;
        each pass shrinks the key's error by the map gradient times ``arm``
        (about 1e-3), far below the map's resolution after the third.  A map
        lookup that raises degrades to the offset-only frame and names no
        map, as row E8 does.
        """
        active_map = self._active_tilt_map()
        offset = self._gravity_offset
        try:
            correction = None
            pose = np.zeros(6)
            for _ in range(3):
                pose[:2] = sk_exec.rest_site_key_xy(terminal, correction)
                correction = levelling.correction_for_pose(
                    offset, active_map, pose)
        except tilt_map.TiltMapError as exc:
            correction = self._tilt_map_degraded('I-LEVEL-4 rest Site', exc)
            active_map = None            # the fallback is offset-only
        source = (float(offset[0]), float(offset[1]),
                  '' if active_map is None else str(active_map.version))
        return correction, source

    def _svc_install_segment(self, request, response):
        """``trajectory/install_segment`` (the registered callback). A thin
        wrapper over :meth:`_svc_install_segment_impl`: a ``check_only``
        request must not move the install bookkeeping, so the two attributes
        :meth:`_reject_segment` writes (``_cycle_plan_wall_ms``,
        ``_last_rejection``) are snapshotted and restored around it -- the
        guard ladder's own refusals included. Any other request is passed
        straight through."""
        if not bool(getattr(request, 'check_only', False)):
            return self._honoured(request,
                                  self._svc_install_segment_impl(request,
                                                                 response))
        plan_wall_ms = self._cycle_plan_wall_ms
        last_rejection = self._last_rejection
        try:
            return self._honoured(request,
                                  self._svc_install_segment_impl(request,
                                                                 response))
        finally:
            self._cycle_plan_wall_ms = plan_wall_ms
            self._last_rejection = last_rejection

    @staticmethod
    def _honoured(request, response):
        """FEAT-74 P6 version-skew guard: an ACCEPTED reply to a CATCH request
        that set ``fixed_tilt_set`` or ``banking_scale_set`` names the values
        this node decoded (``segments.honoured_suffix``), so skill_node can
        tell a current emitter from one that ignored the fields
        (``TILT_NOT_HONOURED``). Runs after the install returned (never on
        the solve or wire-deadline path); every other reply is untouched."""
        if (int(request.kind) == InstallSegment.Request.KIND_CATCH
                and bool(response.accepted)
                and (bool(getattr(request, 'fixed_tilt_set', False))
                     or bool(getattr(request, 'banking_scale_set', False)))):
            response.message = str(response.message) + sk_seg.honoured_suffix(
                _wire_tilt(request.fixed_tilt_rad, request.fixed_tilt_set),
                _wire_banking_scale(request))
        return response

    def _svc_install_segment_impl(self, request, response):
        """The body of ``trajectory/install_segment``: install ONE rest-terminal skill
        segment — the ONE install path of the skill stack (plan § 2.1/§ 2.4),
        and — since the FSM deletion (R4, 2026-09-24, which retired
        ``trajectory/plan_cycle`` / ``_svc_plan_cycle`` / ``PlanCycle.srv``
        outright) — the node's ONLY cycle-install path.

        Guards are in the same order and for the same reasons the retired ring
        used (guard latch -> mode -> seeded -> telemetry fresh). The actual
        planning and splice-vs-fresh-origin decision live in
        ``jugglebot.motion.skills.executor.install_segment`` — pure Python, no
        ROS — which this handler feeds the one thing only a live node has: the
        commanded state (``record`` off ``self._cycle``, or a freshly seeded
        rest via ``_cycle_start_state`` when nothing is streaming or the
        previous segment has ended).
        """
        with self._plan_lock:
            epoch0 = self._install_epoch
        t_wall = time.perf_counter()
        t_now_s = t_wall
        response.accepted = False
        response.code = ''
        response.message = ''
        response.plan_wall_ms = 0.0
        response.splice_k = -1
        response.t0_mono = 0.0
        response.t_event_mono = 0.0
        response.duration_s = 0.0
        response.seeded_post_release = False
        response.t_release_mono = 0.0
        response.planner_mode = ''
        response.carry_zvd = False
        response.margin = math.nan      # P3a: set only by a check_only reply
        # KIND_BUMP (I-CATCH-5): every guard refusal below is TERMINAL for a
        # bump (the attempt is ending; a 40 Hz retry would only spam this
        # service); `_svc_bump_catch` sets its own outcomes explicitly.
        is_bump = int(request.kind) == int(InstallSegment.Request.KIND_BUMP)
        response.terminal = bool(is_bump)
        response.release_offset_xy_mm = [0.0, 0.0]
        response.launch_bias_xy_mm_s = [0.0, 0.0]

        if self._guard_frozen:
            return self._reject_segment(response, _GUARD_LATCHED,
                                        self._guard_frozen_msg(), t_wall)
        if self._lane_frozen:
            return self._reject_segment(response, _GUARD_LATCHED,
                                        self._lane_frozen_msg(), t_wall)
        if self._current_mode != _MOVE_MODE:
            return self._reject_segment(
                response, feas.WRONG_MODE,
                "install_segment requires %s mode (current mode '%s')"
                % (_MOVE_MODE, self._current_mode), t_wall)
        if not self._seeded:
            return self._reject_segment(
                response, feas.STALE_STATE,
                'not streaming/seeded — cannot install a segment', t_wall)
        if not self._robot_state_fresh():
            return self._reject_segment(
                response, feas.STALE_STATE,
                'robot_state telemetry stale — cannot install a segment', t_wall)
        check_only = bool(request.check_only)
        if is_bump and check_only:
            # P3a: a bump is not a segment -- there is nothing to plan, so
            # there is nothing to check. Refused by name, nothing solved.
            return self._reject_segment(
                response, _CHECK_NOT_SUPPORTED,
                'check_only is not defined for KIND_BUMP (nothing solved)',
                t_wall)
        if is_bump:
            return self._svc_bump_catch(request, response, t_wall, epoch0)
        try:
            kind = self._SEGMENT_KINDS[int(request.kind)]
        except (IndexError, ValueError, TypeError):
            return self._reject_segment(
                response, feas.UNREACHABLE,
                'unknown segment kind %r (expected 0..%d)'
                % (request.kind, len(self._SEGMENT_KINDS) - 1), t_wall)

        # THE ONE ROS-clock -> perf crossing for this request, through the
        # node's existing offset (never a second estimator — see
        # `_ros_time_to_perf`). `t_event_s` is a bare float64 seconds field
        # (not a `builtin_interfaces/Time`), so the crossing is the same sum
        # `_ros_time_to_perf` does without that message's two-field unpack.
        # The planner this ONE install is solved with: the request's (skill_node's
        # live parameter -- the same value the nomination and online check
        # plan under), else the node's default for a pre-P3 / hand-built client.
        # Refused by name BEFORE any solve; per install only (the node's own
        # `_segment_cfg` is never mutated).
        req_mode = str(request.planner_mode)
        if req_mode == '':
            seg_cfg = self._segment_cfg
        elif req_mode in uc.PLANNER_MODES:
            seg_cfg = (self._segment_cfg
                       if req_mode == self._segment_cfg.planner_mode else
                       dataclasses.replace(self._segment_cfg,
                                           planner_mode=req_mode))
        else:
            return self._reject_segment(
                response, _PLANNER_MODE,
                'planner_mode %r is not one of %s (nothing solved)'
                % (req_mode, list(uc.PLANNER_MODES)), t_wall)
        # carry-ring-zvd P1c (FEAT-32): the ZVD ring-row flag rides with the
        # planner (the same skill_node parameter selected the nomination and online check). A bool
        # cannot say "absent", so the request's flag is honoured whenever the
        # request names a planner (req_mode != ''); a request with none is the
        # pre-P3 / hand-built client and plans with the node's default
        # (`SegmentConfig.carry_zvd`, None = `PoseConfig()` yaml default).
        req_zvd = bool(request.carry_zvd)
        if req_mode != '' and seg_cfg.carry_zvd != req_zvd:
            seg_cfg = dataclasses.replace(seg_cfg, carry_zvd=req_zvd)
        # FEAT-77: the release shape is NOT taken from the request (this
        # node's parameter is its one source, fenced mid-goal by
        # `_hold_change_blocker`); the request only ASSERTS the value the
        # Attempt was nominated with. Compared against the SAME `seg_cfg`
        # snapshot the solve below uses, so a parameter change landing after
        # this line plans the asserted (old) shape and the NEXT request is
        # refused here. Before any solve, check_only included.
        shape_refusal = release_acc_step_refusal(request, seg_cfg)
        if shape_refusal:
            return self._reject_segment(response, _RELEASE_ACC_STEP,
                                        shape_refusal, t_wall)
        t_event_perf = float(request.t_event_s) + self._ros_to_perf_offset
        # A CATCH-with-throw's release time gets the identical crossing; a
        # plain CATCH's `t_release_s` is 0.0 (the wire's own sentinel for "no
        # throw"), and 0.0 + offset would falsely read as a real instant, so
        # the crossing is applied only when the request actually carries one.
        t_release_perf = (float(request.t_release_s) + self._ros_to_perf_offset
                          if float(request.t_release_s) > 0.0 else 0.0)
        try:
            terminal = self._segment_terminal_from_request(
                kind, request, t_event_perf, t_release_perf)
        except ValueError as exc:
            # A malformed request (FEAT-74 P6: a banking_scale outside [0, 1],
            # a fixed_tilt beside a hold / receive tilt or a carried throw)
            # is refused by the terminal's own validation, nothing solved.
            return self._reject_segment(
                response, feas.UNREACHABLE,
                'malformed %s request: %s' % (kind, exc), t_wall)

        with self._plan_lock:
            cycle = self._cycle
            active = self._active_plan
        record = None
        if cycle is not None and cycle[0] is active:
            plan, meta, t0 = cycle
            record = sk_exec.PlanRecord(plan=plan, meta=meta, t0_s=t0)

        # Fresh vs splice is the SAME predicate `install_segment` uses
        # internally (see its docstring) — computed here too because only the
        # fresh branch needs the node to build a seed at all, and building one
        # (`_cycle_start_state`) verifies rest and costs the E8 tilt lookup.
        seed_rest = None
        # The lead this install reserves is PER KIND (2026-10-16,
        # `schedule.install_lead_s`): FRESH_THROW_LEAD_S (LEAD_KNOTS + 4 knots,
        # 250 ms of solve budget) for a THROW, LEAD_S (LEAD_KNOTS, 150 ms) otherwise. It
        # must be the SAME number the schedule dispatched the skill by
        # (`Skill.dispatch_s = t_abs - window - lead`): the reserved origin
        # `t_now + lead` then lands on the skill's own splice base and the
        # planned window is the schedule's. A node-side LEAD_S under a
        # schedule-side 13-knot lead would plan the THROW over window + 0.1 s
        # (the release would not move, the origin would) -- the 2026-10-02
        # class `reserve_fresh_lead` closed. The request carries no lead, so
        # both ends derive it from the kind through one function.
        lead_s = sk_sched.install_lead_s(kind)
        # BUG-95 (2026-11-16): the decision reads `install_is_fresh`, the
        # executor's ONE spelling, whose lead is `splice_lead_s` -- the lead
        # the splice knot is placed with -- so a long REST whose record ends
        # inside its window-scaled splice lead is fresh, never a splice
        # clamped onto the record's last knot. Such a REST
        # (`rest_waits_for_end`: the record still streams past `t_now +
        # lead_s`) is planned from the record's terminal rest at the
        # record's END, so it is seeded from the record (no live seed) and
        # hands the wire over at its origin like any non-REST install. It
        # skips the grid snap below because the executor anchors it on the
        # grid itself (`_ceil_to_knot_grid` of the record's end, and of a
        # REBASED origin), and caps its REBASE slide at
        # `BAND_REST_SLIDE_CAP_KNOTS` (8 knots), past which the worker refuses
        # SPLICE_TOO_LATE as the clamped splice did (TKT-76, 2026-11-25).
        fresh = sk_exec.install_is_fresh(record, kind, terminal, t_now_s,
                                         lead_s)
        rest_waits_for_end = fresh and sk_exec.fresh_rest_waits_for_end(
            record, kind, t_now_s, lead_s)
        if fresh and not rest_waits_for_end:
            # `record` STILL STREAMING at this instant (`t_now_s <
            # record.end_s`) is the one `fresh` sub-case the LIVE at-rest test
            # below must not run on (found 2026-10-02 while landing
            # `reserve_fresh_lead`, `scratchpad/probe_rest_tail.py/.out`): a
            # REST keeps moving right up to its own last knot — 2.4-33 mm/s
            # 25 ms before the end on the schedule's own park/pretilt moves —
            # so `_cycle_start_state`'s rest bound (0.3 mm/s platform, 0.2
            # rev/s hand, scaled off the live leg/hand vel limits) reads that
            # motion as "not at rest" on every fresh install dispatched before
            # the record's real end. Under the dispatch look-ahead that is
            # exactly what happens: a reload CATCH dispatches at the pre-tilt
            # REST's NOMINAL end (`schedule.py`'s `pretilt_end_rel`, which is
            # also the CATCH's own `dispatch_s`), and a REBASED pre-tilt REST
            # (R5 sitting 2 measured +0.16-0.18 s) ends AFTER that nominal
            # instant — so the record is provably still on the wire when this
            # handler runs, fail-closed on a machine that is doing exactly
            # what it was told to.
            #
            # The fix is not to loosen the rest bound — it is to stop asking
            # the LIVE state that question at all. `fresh`'s own test
            # (`install_is_fresh`: `t_now_s + splice_lead_s >= record.end_s`) is the exact claim `t0 >=
            # record.end_s` once `reserve_fresh_lead` (below) plants the new
            # segment's origin at `t0 = t_now_s + lead_s`: by construction the
            # record WILL have reached ITS OWN terminal rest (plan § 0, every
            # segment rest-terminal) by the time this new segment's knot 0 is
            # due, however fast it is moving right now. The seed this install
            # needs is that terminal rest — `record.plan.pose[-1]` /
            # `record.plan.hand_rev[-1]`, EXACT zero velocity and
            # acceleration — not a snapshot of motion the machine will have
            # already left behind by `t0`. That is exactly what
            # `install_segment` builds on its own (`_rest_seed`) whenever it
            # is handed a `record` and no `seed_rest`, with no separate live-
            # telemetry re-verification layered on top — the same trust a
            # SPLICE already places in `record` (it seeds off
            # `record.meta`/`state_at_knot` alone, no live-state gate at all).
            # So here that leaves `seed_rest` at its `None` default: no live
            # read, no E8 tilt lookup (the correction is inherited from the
            # record's own `levelling_correction`, exactly as a chained window
            # already does), no at-rest numeric test to fail.
            #
            # A record that has ALREADY reached its end (`record.end_s <=
            # t_now_s` — no record streamed inside the lead, or there is no
            # record at all) is UNCHANGED: `_cycle_start_state` still runs,
            # because that is the one place the MEASURED-vs-commanded hand
            # RECONCILIATION lives (2026-09-16 defect: a hand park that
            # bypasses this emitter leaves a stale commanded belief behind,
            # and only a truly-settled rest can be safely corrected against
            # the encoder — see that method's docstring). Skipping it
            # unconditionally whenever `record is not None` would silently
            # drop that reconciliation for every ordinary fresh install too,
            # which is not this defect's class.
            #
            # A fresh REST is the other exception (audit, 2026-10-02):
            # `install_segment` reserves NO lead for it (`reserved = ... and
            # kind != REST` — a REST's origin is `t_now_s` itself, it carries
            # no event to protect), so a fresh REST dispatched while the
            # previous record still streams starts NOW, from wherever the
            # machine IS. Its right seed is therefore the live state, moving
            # or not — `_cycle_start_state`'s post-release branch builds
            # exactly that — never the record's not-yet-reached terminal
            # rest, which would put up to `lead_s` of REST-tail motion
            # (2.4-33 mm/s, `probe_rest_tail.py`) between the seed and the
            # machine at knot 0 with only `_install_continuity_ok`'s
            # solve-latency tolerance in the way.
            if (record is None or t_now_s >= record.end_s
                    or kind == sk_seg.REST):
                seed_rest, code, err = self._cycle_start_state(uc.SETTLE)
                if seed_rest is None:
                    return self._reject_segment(
                        response, code, '%s — cannot seed a segment' % (err,), t_wall)
            # t0 snapping (C2FF spec, 2026-09-14): a FRESH origin installs
            # `install_segment`'s `t0 = t_now_s` verbatim for a REST, and
            # `t0 = t_now_s + lead_s` for a THROW/CATCH (`reserve_fresh_lead`
            # below, 2026-10-02 — `lead_s` is whole knots, LEAD_KNOTS or
            # FRESH_THROW_LEAD_KNOTS for a THROW, so the
            # origin stays on the grid), so snapping the FIRST un-emitted grid
            # knot in HERE is the one
            # place that origin is ever set for this (hand-carrying) install
            # path. Safe to move `t_now_s` forward by up to one knot either
            # way: when `seed_rest` was built above it is an EXACT rest
            # (pose, zero vel, zero accel), unchanged by WHEN within that rest
            # window it is sampled; when it was left `None`, `install_segment`
            # seeds from `record`'s own terminal rest, which is a property of
            # `record` alone and does not depend on `t_now_s` either. The
            # SPLICE branch below is untouched: its `t_now_s` stays real wall
            # time, because the chain's t0 is already on the grid when the running record's t0 is (a REBASED fresh REST's t0 is not; the fresh
            # origin that seeded it was) — see the `fresh` predicate above,
            # which recomputes the identical way `install_segment` does, so a
            # monotonic forward snap here cannot flip that predicate's answer
            # inside it.
            t_now_s = self._snap_t0_to_grid(t_now_s)

        # The install-time lookahead check `install_segment` makes on a splice
        # reads the clock AFTER the solve (it is handed the clock itself, not a
        # value taken here): the whole question is whether the solve outran the
        # wire, and a read taken before the solve cannot see the solve's own
        # duration (see `install_segment`'s `t_install_s` docstring).
        #
        # `reserve_fresh_lead=True` (2026-10-02, R5 sitting 2): an
        # event-bearing fresh origin gets the dispatch lead the schedule
        # reserved — origin `t_now + lead_s`, the splice's SOLVE_BUDGET, no
        # skipped knot. Between this install and that origin the wire keeps
        # playing the RUNNING record (I-INSTALL-1, `_stream_plan_locked`; until
        # 2026-10-16 it played the new plan's knot 0 from install, which cut a
        # still-moving REST short and stepped onto its terminal rest), and the
        # plan starts on the grid at `t0` (see `install_segment`).
        #
        # THE SOLVE RUNS IN THE WORKER PROCESS (`self._segment_solver`), every
        # input shipped by value (live-mutable `cfg`/`limits` reach the next
        # install by construction).  `deadline_s` is the instant after which a
        # result is useless: THROW/CATCH `t_wall + lead_s + dt`, REST
        # `t_wall + SOLVER_REST_DEADLINE_S`.  The executor's post-solve lateness
        # read happens IN the worker, +REPLY_TRANSIT_ALLOW_S; `reply.t_inst_s`
        # carries that instant back for the transit check below.
        #
        # PINNED SPLICE (2026-10-14): a CATCH that follows a release splices AT
        # that release knot whatever its dispatch instant
        # (`executor._snap_to_release`), and the schedule dispatches it
        # HANDOFF_LEAD_S early to buy solve time for exactly that reason -- so
        # its wire cliff is `t0 + (k_rel - WIRE_READ_KNOTS)*dt`, not
        # `t_wall + lead_s + dt`.  The node computes the executor's own splice
        # knot BEFORE the solve (`splice_knot_for`, the same helper the worker
        # runs on the same inputs) and waits until the LATER of the two, the
        # cliff term less REPLY_TRANSIT_ALLOW_S (the worker's own early read), so
        # it never waits past the instant the executor itself would refuse.  An
        # unpinned splice's cliff (`k_s` = first knot >= t_now + LEAD_S) is
        # `SOLVE_BUDGET_KNOTS` to +1 knot out (150-175 ms), inside the default, so only a pinned splice can move
        # it.  Fresh origins keep the default.
        splice_k_pre = None
        if kind == sk_seg.REST:
            deadline_s = t_wall + sk_solver.SOLVER_REST_DEADLINE_S
        else:
            deadline_s = (t_wall + lead_s
                          + float(hw.JB_TRAJ_KNOT_DT_S))
            if not fresh and kind in (sk_seg.THROW, sk_seg.CATCH):
                try:
                    splice_k_pre, _post = sk_exec.splice_knot_for(
                        record, kind, terminal, t_now_s, lead_s)
                except Exception:   # noqa: BLE001 - the worker re-derives
                    # it and answers any error as a refusal; keep the default
                    splice_k_pre = None
                if splice_k_pre is not None:
                    deadline_s = max(
                        deadline_s,
                        sk_exec.splice_cliff_s(record, splice_k_pre)
                        - sk_solver.REPLY_TRANSIT_ALLOW_S)
        if check_only:
            return self._check_segment_reply(
                request, response, t_wall, kind, record, seed_rest, terminal,
                t_now_s, lead_s, seg_cfg, deadline_s)
        self._solve_seq += 1
        # Live-hold guard (`_on_set_parameters`): a solve in flight is "a goal
        # active" for the pre_release_hold_s refusal. The cfg it planned with
        # was captured above, so this only fences the NEXT parameter write.
        self._solves_in_flight += 1
        try:
            reply = self._segment_solver.solve(sk_solver.SegmentSolveRequest(
                seq=self._solve_seq, record=record, seed_rest=seed_rest,
                kind=kind, terminal=terminal, t_now_s=t_now_s,
                lead_s=lead_s, cfg=seg_cfg,
                limits=self._limits, geom=self._geom,
                warm_start=self._segment_warm_start,
                reserve_fresh_lead=True, deadline_s=deadline_s))
        finally:
            self._solves_in_flight -= 1
        new_record, result = reply.new_record, reply.result

        if not result.accepted:
            code, message = result.code, result.message
            if code == sk_solver.SKIPPED_LATE:
                # The wire deadline passed with no answer: the same physical
                # fact as a late solve, under the timing code the node's own
                # `fresh` predicate implies (a REST has no event to be late for
                # -> the solver is simply not answering).
                if kind == sk_seg.REST:
                    code = SOLVER_UNAVAILABLE
                else:
                    code = (sk_exec.ORIGIN_TOO_LATE if fresh
                            else sk_exec.SPLICE_TOO_LATE)
                message = 'solver did not answer by the wire deadline'
                check = 'node-wait'
            else:
                check = 'worker:%s' % (code,)
            return self._reject_segment(
                response, code, message, t_wall,
                timing=self._refusal_timing(
                    check, reply, t_wall, deadline_s, record,
                    splice_k_pre, fresh))
        if self._hold_superseded(epoch0):
            return self._reject_segment(
                response, _SUPERSEDED_BY_HOLD,
                'a trajectory/hold landed while this install_segment was '
                'solving — the segment it plans was cancelled; the hold keeps '
                'the wire', t_wall)
        # I-INSTALL-1 (2026-10-16): every install here except a fresh REST
        # hands the wire over AT ITS ORIGIN, not at install (`_install`'s
        # `stream_handoff`): the running record plays on to `t0`. So the
        # continuity question is asked at `max(now, t0)` -- for a reserved-lead
        # fresh origin that is `t0` itself: does the running record (the
        # stream view, `_current_state(at_mono=t0)`) arrive EXACTLY on this
        # plan's knot 0? A rest-terminal record that ends by `t0` does, with
        # zero step by construction; one that does not (a hold/stop/move
        # landed meanwhile, or a record that will not reach its own terminal
        # by `t0`) still refuses STALE_STATE. A splice before its head's
        # origin compares at `t0` too, where its pre-splice head is
        # bit-identical to the head it replaces. A fresh REST keeps the
        # install-instant check: its origin is now and it takes the machine
        # from its live state.
        stream_handoff = not (fresh and kind == sk_seg.REST
                              and not rest_waits_for_end)
        if stream_handoff:
            # fresh: exactly `t0` (a late origin is the reply-transit guard's
            # ORIGIN_TOO_LATE below, not a continuity question); splice: the
            # later of now and its head's origin.
            at_check = (float(new_record.t0_s) if fresh else
                        max(time.perf_counter(), float(new_record.t0_s)))
            tau_now = at_check - float(new_record.t0_s)
        else:
            at_check, tau_now = None, 0.0
        if (fresh and stream_handoff and record is not None
                and float(new_record.t0_s) < record.end_s - 1e-9):
            # Not reachable from the schedule's compilers (`fresh` already
            # implies `t_now + splice_lead_s >= record.end_s` (see
            # `install_is_fresh`); a band REST's origin is exactly
            # `record.end_s`, so this guard stays unreachable for it, and the grid snap only
            # moves the origin later); refused rather than truncating a
            # running record mid-motion at the switch.
            return self._reject_segment(
                response, feas.STALE_STATE,
                'fresh origin %.4f s precedes the running record\'s end '
                '%.4f s — the switch would truncate it'
                % (float(new_record.t0_s), record.end_s), t_wall)
        if not self._install_continuity_ok(new_record.plan, tau_now,
                                           at_mono=at_check):
            return self._reject_segment(
                response, feas.STALE_STATE,
                'commanded state moved during planning (%s) — retry'
                % (self._continuity_detail,), t_wall)
        # REPLY-TRANSIT GUARD (the one guard the process split adds).
        # In-process, the executor's post-solve wire check and `_install` ran
        # microseconds apart.  Now `splice_at`, the reply's pickle, the pipe and
        # the unpickle sit between them -- MEASURED 2026-10-13 at 6-9 ms after
        # the worker's lateness read (real CATCH, 34 ms solve), more than the
        # 3 ms `reply.t_inst_s` allowance, which would refuse EVERY real
        # splice.  So the node re-evaluates the executor's own arithmetic
        # (`install_segment`: `k_s > floor((t - t0)/dt) + WIRE_READ_KNOTS`;
        # a reserved fresh origin is the same rule with k_s = 0) at ITS clock
        # immediately before `_install`: refuse iff the wire could already be
        # past the splice knot.  One control cycle (dt 25 ms): the emitter keeps
        # sampling the OLD record through the solve; a plan is spliced only while
        # its first new knot is still > WIRE_READ_KNOTS (75 ms at emit lead 0) ahead of the wire
        # at the install instant, so the wire never sees a late splice.  A
        # SIGSTOPped node (lane-latch rehearsal) wakes to a reply seconds late
        # and refuses here -- fail closed.  A fresh REST gets its own stall fence
        # (see `_reply_outran_wire`): its origin is rebased at the WORKER's clock.
        if self._reply_outran_wire(new_record, result, kind, fresh,
                                   reply.t_inst_s):
            return self._reject_segment(
                response,
                sk_exec.ORIGIN_TOO_LATE if fresh else sk_exec.SPLICE_TOO_LATE,
                'reply transit outran the wire deadline — the first new knot '
                'is no longer %d knots ahead of the wire; nothing installed'
                % (sk_exec.WIRE_READ_KNOTS,),
                t_wall,
                timing=self._refusal_timing(
                    'transit', reply, t_wall, deadline_s, new_record,
                    None if fresh else int(result.splice_k), fresh))
        if not self._install(new_record.plan, t0=new_record.t0_s,
                             require_epoch=epoch0,
                             cycle=(new_record.plan, new_record.meta,
                                    new_record.t0_s),
                             cycle_owner=_OWNER_SEGMENT,
                             reset_replans=True,
                             stream_handoff=stream_handoff):
            return self._reject_segment(
                response, _SUPERSEDED_BY_HOLD,
                'a trajectory/hold landed while this install_segment was '
                'solving — the segment it plans was cancelled; the hold keeps '
                'the wire', t_wall)
        self._segment_warm_start = reply.warm_start
        # The carried release's wall-clock instant, off the SAME segment the
        # accepted install just planned (`seg.release_t_s` — None for every
        # shape but a CATCH-with-throw): the identical `splice_k*dt + segment
        # time` sum `result.event_t_s` uses above, applied to the second event
        # a catch-with-throw segment carries.
        t_release_mono = 0.0
        if reply.release_t_s is not None:
            dt = float(new_record.plan.dt)
            t_release_mono = (float(new_record.t0_s)
                              + float(result.splice_k) * dt
                              + float(reply.release_t_s))
        return self._accept_segment(response, kind, int(request.ball_id),
                                    new_record, result, t_wall,
                                    t_release_mono=t_release_mono,
                                    solve_s=float(reply.solve_s),
                                    solve_cpu=_solve_cpu_suffix(reply),
                                    planner_mode=self._solved_planner_mode(
                                        kind, terminal, new_record, seg_cfg),
                                    carry_zvd=self._solved_carry_zvd(
                                        kind, terminal, new_record, seg_cfg))

    def _check_segment_reply(self, request, response, t_wall, kind, record,
                             seed_rest, terminal, t_now_s, lead_s, seg_cfg,
                             deadline_s):
        """P3a ``check_only``: PLAN the resolved segment, install nothing.

        Reached from ``_svc_install_segment`` after the request is fully
        resolved (guards, terminal, record / seed, lead, deadline), so a check
        sees exactly the inputs an install would. It never touches ``_cycle``,
        ``_active_plan``, ``_segment_warm_start``, the install epoch, the
        stream or any latch, and never reaches the continuity / hold-superseded
        / reply-transit / ``_install`` paths: the solver worker's CHECK request
        (``check=True``) returns a verdict, not a record. It still counts as a
        solve in flight (the live-hold parameter fence).

        A worker refusal (SOLVER_UNAVAILABLE, SKIPPED_LATE) is passed through
        under its OWN code: a check has no wire cliff of its own, so SKIPPED_LATE
        is NOT mapped onto ORIGIN_TOO_LATE / SPLICE_TOO_LATE as an install's
        is.
        """
        self._solve_seq += 1
        self._solves_in_flight += 1
        try:
            reply = self._segment_solver.solve(sk_solver.SegmentSolveRequest(
                seq=self._solve_seq, record=record, seed_rest=seed_rest,
                kind=kind, terminal=terminal, t_now_s=t_now_s,
                lead_s=lead_s, cfg=seg_cfg,
                limits=self._limits, geom=self._geom,
                warm_start=self._segment_warm_start,
                reserve_fresh_lead=True, deadline_s=deadline_s,
                check=True))
        finally:
            self._solves_in_flight -= 1
        result = reply.result
        margin = float(getattr(reply, 'margin', math.nan))
        response.accepted = bool(result.accepted)
        response.code = str(result.code)
        response.message = str(result.message)
        response.margin = margin
        response.plan_wall_ms = (time.perf_counter() - t_wall) * 1e3
        # `_cycle_plan_wall_ms` / `_last_rejection` are install bookkeeping:
        # a check must not move what the status line reports for installs.
        self.get_logger().info(
            'check_segment %s %s: %s code=%s margin=%.3f, plan %.1f ms, '
            'solve %.1f ms%s'
            % (kind, ball_label(int(request.ball_id)),
               'planned' if response.accepted else 'refused',
               response.code, margin, response.plan_wall_ms,
               float(reply.solve_s) * 1e3, _solve_cpu_suffix(reply)))
        return response

    def _svc_bump_catch(self, request, response, t_wall: float, epoch0):
        """``KIND_BUMP``: re-aim the ACTIVE record's catch as a platform-xy
        bump (I-CATCH-5, ``motion/skills/bump.py``) — no solve, same ``t0``,
        hand arrays untouched. Reached only past the install guard ladder
        (guard latch, lane latch, mode, seeded, telemetry fresh).

        The 40 Hz walk (written before the code, CLAUDE.md)
        ----------------------------------------------------
        Clocks: the request's ``t_dispatch_s`` / ``t_event_s`` are ROS-clock
        instants, crossed to ``perf_counter`` through ``_ros_to_perf_offset``
        (the one crossing every install uses).  Knot ``k`` of the record is due
        on the wire at ``t0 + k·dt``; the emitter ships up to
        ``WIRE_READ_KNOTS`` (3 at emit lead 0) knots ahead, so at instant ``t`` the wire may
        hold knots ``<= k_wire(t) = floor((t - t0)/dt) + 3``.

        1. Dispatch (executor tick, instant ``t_d``): ``k_wire(t_d)`` is the
           last knot the wire can have read; ``k_b = k_wire(t_d) + 2``.
        2. Service entry (this method, ``t_s >= t_d``, the ~2-10 ms of DDS
           transit): ``bump.bump_record`` refuses ``SPLICE_TOO_LATE``
           (non-terminal, record untouched) if ``k_b <= k_wire(t_s)`` — i.e.
           the transit already cost two knots — else builds the bumped plan:
           knots ``0..k_b`` bit-identical (asserted there), first changed knot
           ``k_b + 1``, gated by ``validate_cycle`` at ``self._limits``.  The
           compute runs OUTSIDE ``_plan_lock`` (the emitter keeps streaming
           the unbumped record meanwhile; it is the same plan object, so
           nothing it reads changes).
        3. Swap (``_install`` under ``_plan_lock``, instant ``t_w``): the
           precondition re-checks, in the same acquisition, that the record is
           still the active one (identity: a hold / stop / backstop freeze in
           between wins), that no StreamHandoff is pending (``BUMP_HANDOFF``),
           and ``k_b > k_wire(t_w)`` (``SPLICE_TOO_LATE`` again, at the true
           swap instant).  Then ``_active_plan`` = the bumped plan with the
           SAME ``t0``; the record tuple is rewritten in the same acquisition.
        4. Next emitter ticks: the emitter samples ``(plan, t0)`` from
           ``_stream_plan_locked`` — now the bumped plan.  Every knot it can
           newly ship is ``> k_wire(t_w)``; knots ``<= k_b`` (which includes
           everything already shipped, and at least one more) are identical
           to what it shipped before, so neither the position nor the velocity
           feed-forward steps at the swap.  The first knot that differs,
           ``k_b + 1``, carries ``pose + b`` and ``pose_vel + ḃ`` (exact
           derivative); the Teensy's 500 Hz Hermite through it is C1, its
           acceleration/jerk are what the gate measured.  The hand lane reads
           ``hand_rev`` / ``hand_vel_rps`` — the same values (asserted here).

        StreamHandoff (I-INSTALL-1): while a fresh-origin install's handoff is
        pending the wire is playing the SOURCE record, not ``_active_plan``,
        and the bump would edit a plan the wire has not started — refused
        ``BUMP_HANDOFF``, non-terminal (the handoff completes at its origin,
        within a lead; the executor retries on its next tick).  The swap
        passes ``stream_handoff=False`` (the origin is in the past anyway).

        Timing on a refusal: :meth:`_refusal_timing` is NOT used — there is no
        solve, no worker reply and no splice cliff.  A bump refusal's DEBUG
        line carries ``check=bump:<code>, plan X ms, k_b, k_wire@dispatch,
        k_wire@node, dispatch->entry +Y ms`` (:meth:`_bump_timing`).
        """
        off = float(self._ros_to_perf_offset)
        t_catch = float(request.t_event_s) + off
        t_disp = float(request.t_dispatch_s) + off
        delta = np.asarray(request.bump_delta_xy_mm, dtype=float).reshape(2)

        def reject(code, terminal, message, res=None, rec_t0=None, dt=None):
            response.terminal = bool(terminal)
            if res is not None:
                response.splice_k = int(res.k_b)
                response.release_offset_xy_mm = [
                    float(v) for v in res.release_offset_xy_mm]
                response.launch_bias_xy_mm_s = [
                    float(v) for v in res.launch_bias_xy_mm_s]
            timing = ''
            if rec_t0 is not None:
                timing = self._bump_timing(code, t_wall, t_disp, rec_t0, dt,
                                           None if res is None else res.k_b)
            return self._reject_segment(response, code, message, t_wall,
                                        timing=timing)

        with self._plan_lock:
            cycle = self._cycle
            active = self._active_plan
            stream, _st0 = self._stream_plan_locked()
        if (cycle is None or cycle[0] is not active
                or not isinstance(active, CyclePlan)):
            return reject(sk_bump.BUMP_NO_RECORD, True,
                          'bump: no active segment record to bump')
        plan, meta, t0 = cycle
        dt = float(plan.dt)
        if stream is not active:
            return reject(sk_bump.BUMP_HANDOFF, False,
                          'bump: a StreamHandoff is pending — the wire is not '
                          'yet playing the record this catch is in',
                          rec_t0=t0, dt=dt)
        t_c_plan = t_catch - float(t0)
        if not any(abs(float(cm.t_s) - t_c_plan) <= dt / 2.0
                   for cm in meta.catches):
            return reject(sk_bump.BUMP_NO_RECORD, True,
                          'bump: the active record holds no catch at %.3f s '
                          '(plan clock)' % (t_c_plan,), rec_t0=t0, dt=dt)
        res, _k_wire = sk_bump.bump_record(
            plan, meta, float(t0), t_disp, delta, t_catch, self._limits,
            self._geom, t_apply_s=time.perf_counter())
        if not res.accepted:
            return reject(res.code, res.terminal, 'bump declined: %s'
                          % (res.message,), res=res, rec_t0=t0, dt=dt)
        # I-CATCH-5: the hand lane is never touched by a bump.
        assert np.array_equal(res.plan.hand_rev, plan.hand_rev)
        assert np.array_equal(res.plan.hand_vel_rps, plan.hand_vel_rps)
        why = []

        def still_ok():
            # Under `_plan_lock` (via `_install`): identity, handoff, k_wire.
            if self._active_plan is not plan or self._cycle is not cycle:
                why.append((sk_bump.BUMP_NO_RECORD, True,
                            'bump: the record was superseded while the bump '
                            'was computed'))
                return False
            h = self._handoff
            if h is not None and h.head is self._active_plan:
                why.append((sk_bump.BUMP_HANDOFF, False,
                            'bump: a StreamHandoff appeared before the swap'))
                return False
            k_now = sk_bump.k_wire_at(float(t0), time.perf_counter(), dt)
            if int(res.k_b) <= k_now:
                why.append((sk_bump.BUMP_SPLICE_TOO_LATE, False,
                            'bump: k_b %d <= k_wire %d at the swap'
                            % (int(res.k_b), k_now)))
                return False
            return True

        if not self._install(res.plan, t0=float(t0), require_epoch=epoch0,
                             cycle=(res.plan, res.meta, float(t0)),
                             cycle_owner=_OWNER_SEGMENT, reset_replans=True,
                             stream_handoff=False, precondition=still_ok):
            if why:
                code, terminal, msg = why[0]
                return reject(code, terminal, msg, res=res, rec_t0=t0, dt=dt)
            return reject(_SUPERSEDED_BY_HOLD, True,
                          'a trajectory/hold landed while the bump was '
                          'computed — the hold keeps the wire', res=res)
        # `_install` cleared the predicted peaks; write the bumped record's
        # (res.report is the validate_cycle report of the bumped plan), AFTER it.
        self._last_peak_vel_mmps = res.report.peak_leg_vel_mmps
        self._last_peak_acc_mmps2 = res.report.peak_leg_acc_mmps2
        self._last_peak_jerk_mmps3 = res.report.peak_leg_jerk_mmps3
        response.accepted = True
        response.code = feas.OK
        response.terminal = False
        response.message = str(res.message) + self._wire_state_suffix()
        response.splice_k = int(res.k_b)
        response.t0_mono = float(t0)
        response.t_event_mono = float(t_catch)
        response.duration_s = float(res.plan.total_duration)
        rel = [float(r.t_s) for r in res.meta.releases if float(r.t_s) > t_c_plan]
        response.t_release_mono = (float(t0) + min(rel)) if rel else 0.0
        response.release_offset_xy_mm = [float(v)
                                         for v in res.release_offset_xy_mm]
        response.launch_bias_xy_mm_s = [float(v) for v in res.launch_bias_xy_mm_s]
        response.plan_wall_ms = (time.perf_counter() - t_wall) * 1e3
        self._cycle_plan_wall_ms = response.plan_wall_ms
        self.get_logger().debug(
            'install_segment BUMP %s: k_b=%d, plan %.1f ms, %s'
            % (ball_label(int(request.ball_id)), int(res.k_b),
               response.plan_wall_ms, res.message))
        return response

    @staticmethod
    def _bump_timing(code, t_wall, t_disp, t0, dt, k_b) -> str:
        """The bump's refusal timing line (see :meth:`_svc_bump_catch`)."""
        now = time.perf_counter()
        parts = ['check=bump:%s' % (code,),
                 'plan %.1f ms' % ((now - t_wall) * 1e3,)]
        if k_b is not None:
            parts.append('k_b %d' % (int(k_b),))
        parts.append('k_wire@dispatch %d'
                     % (sk_bump.k_wire_at(float(t0), t_disp, float(dt)),))
        parts.append('k_wire@node %d'
                     % (sk_bump.k_wire_at(float(t0), now, float(dt)),))
        parts.append('dispatch->entry +%.1f ms' % ((t_wall - t_disp) * 1e3,))
        return ', '.join(parts)

    @staticmethod
    def _reply_outran_wire(new_record, result, kind, fresh,
                           t_inst_s=math.inf) -> bool:
        """The executor's lateness arithmetic, at the NODE's clock (see the
        reply-transit guard in ``_svc_install_segment``).

        A fresh REST has no k_s rule (the full ``k_s = 0`` test at the node's
        later clock would refuse every fresh REST: its origin is the dispatch
        instant, or the worker's ``t_inst + WIRE_READ_KNOTS*dt`` when the solve
        outran it, so ``t0`` is at or behind ``now`` by construction).  A band
        REST (BUG-95) is the exception to that description, not to the fence:
        its origin is a grid anchor AHEAD of the worker's clock by (0, 1] knot
        past the wire read, and it takes this same stall fence BY DESIGN: the
        knots already sent are the old record's held rest, which is the REST's
        knot 0, so transit inside the fence cannot open a step.  Its fence
        is a STALL test instead: refuse iff the node reads the reply more than
        ``FRESH_REST_STALL_FENCE_S`` (``0.5*WIRE_READ_BASE_KNOTS*dt`` = 37.5 ms at
        every emit lead: a rebased origin's headroom over the first frame is
        2 knots whatever the lead, I-WIRE-7)
        after the worker's own clock read (``t_inst_s - REPLY_TRANSIT_ALLOW_S``).
        Normal transit + splice work measured 6-9 ms; a SIGSTOP / long GC /
        descheduling is seconds-to-tens-of-ms and would otherwise install a REST
        whose rebased origin is already in the past.  ``inf`` (in-process
        double) never trips it.
        """
        dt = float(new_record.plan.dt)
        if fresh and kind == sk_seg.REST:
            if not math.isfinite(t_inst_s):
                return False
            stall_s = (time.perf_counter()
                       - (t_inst_s - sk_solver.REPLY_TRANSIT_ALLOW_S))
            return stall_s > sk_exec.FRESH_REST_STALL_FENCE_S
        k_s = 0 if fresh else int(result.splice_k)
        k_wire = (int(math.floor((time.perf_counter() - new_record.t0_s) / dt))
                  + sk_exec.WIRE_READ_KNOTS)
        return k_s <= k_wire

    @staticmethod
    def _solved_planner_mode(kind, terminal, record, seg_cfg) -> str:
        """The planner formulation this install was SOLVED with, for the reply.

        Read off the record's ``CycleMeta.planner_mode`` — what the planner
        actually ran, never the mode the request asked for: only a CATCH
        carrying its throw can be solved under ``pose`` (``segments.
        _plan_catch_throw``), every other shape is the level program in both
        modes, and a pose request whose folded window fell back to level (no
        pose spec) must say so.  ``unified_cycle.extend`` carries the HEAD
        window's mode onto the joined meta (I-PLAN-13 b), so the joined
        CATCH+SETTLE segment reports the carry's formulation."""
        return str(getattr(record.meta, 'planner_mode', '') or 'level')

    @staticmethod
    def _solved_carry_zvd(kind, terminal, record, seg_cfg) -> bool:
        """The ``carry_zvd`` flag this install was SOLVED with, for the reply:
        the planned flag when the solved window was the pose formulation (the
        only one with ring rows), ``False`` otherwise -- the same
        what-actually-ran rule as :meth:`_solved_planner_mode`.  A node-default
        ``None`` reads the ``PoseConfig()`` yaml default."""
        if str(getattr(record.meta, 'planner_mode', '') or 'level') != 'pose':
            return False
        if seg_cfg.carry_zvd is None:
            return bool(sk_seg.CARRY_ZVD_DEFAULT)
        return bool(seg_cfg.carry_zvd)

    def _accept_segment(self, response, kind, ball_id, record, result, t_wall,
                        t_release_mono: float = 0.0, solve_s: float = 0.0,
                        planner_mode: str = '', solve_cpu: str = '',
                        carry_zvd: bool = False):
        """Fill ``response`` from an INSTALLED segment. Mirrors ``_accept_cycle``."""
        response.accepted = True
        response.code = feas.OK
        # A5 (ARMING_CONTRACT): an accepted install on a disarmed wire is loud,
        # exactly as every other motion accept on this node is. Missing here until
        # 2026-09-13 — the one accept path added at R2 did not carry the suffix.
        response.message = str(result.message) + self._wire_state_suffix()
        response.splice_k = int(result.splice_k)
        response.t0_mono = float(record.t0_s)
        response.t_event_mono = float(record.t0_s) + float(result.event_t_s)
        response.duration_s = float(record.plan.total_duration)
        response.seeded_post_release = bool(result.seeded_post_release)
        response.t_release_mono = float(t_release_mono)
        response.planner_mode = str(planner_mode)
        response.carry_zvd = bool(carry_zvd)
        response.plan_wall_ms = (time.perf_counter() - t_wall) * 1e3
        self._cycle_plan_wall_ms = response.plan_wall_ms
        self.get_logger().debug(
            'install_segment %s %s: splice_k=%d, plan %.1f ms, event tau '
            '%.3f s, solve %.1f ms%s, planner %s%s'
            % (kind, ball_label(ball_id), response.splice_k, response.plan_wall_ms,
               float(result.event_t_s), solve_s * 1e3, solve_cpu,
               response.planner_mode,
               self._peaks_suffix(record, int(result.splice_k))))
        return response

    @staticmethod
    def _own_hand_peak_acc(plan, k_from: int) -> float:
        """Exact peak |Hand acceleration| (rev/s^2) over the plan's spans from knot
        ``k_from - 1`` (the seam span) to the end -- THIS segment's own peak, not
        the buffer's running maximum (``unified_cycle._merged_peaks`` carries a
        bumped catch's peak onto every later install; 2026-11-02 debrief).  The
        hand is a cubic Hermite per span, so its acceleration is linear in the
        span and the ends bound it (``feasibility._hand_span_extrema``'s closed
        form, vectorised: a few array ops, no loop over knots)."""
        k0 = max(0, int(k_from) - 1)
        p = np.asarray(plan.hand_rev, dtype=float)[k0:]
        v = np.asarray(plan.hand_vel_rps, dtype=float)[k0:]
        if p.shape[0] < 2:
            return 0.0
        h = float(plan.dt)
        d = (p[:-1] - p[1:]) / h
        a_q = 6.0 * d + 3.0 * (v[:-1] + v[1:])
        b_q = -6.0 * d - 4.0 * v[:-1] - 2.0 * v[1:]
        return float(np.max(np.maximum(np.abs(b_q), np.abs(2.0 * a_q + b_q))) / h)

    def _peaks_suffix(self, record, splice_k: int = 0) -> str:
        """The accepted plan's gate peaks as a share of the LIVE limits, for the
        install line (2026-11-01: the Runbook asked for per-catch peak Hand
        acceleration and the log carried it only on refusals).  Format only: reads
        the ``FeasibilityReport`` the solve already attached to the record's meta
        (no sampling, nothing on the 40 Hz path); '' when the record carries no
        report.  The leg peaks are the report's maxima over the six legs.

        The Hand acceleration is THIS segment's own peak, recomputed from the
        installed plan's knots from the seam on; the report's value is a running
        maximum over the whole plan buffer, so it is printed separately as
        ``buffer max``, as are the leg peaks (a leg range gate is a full
        ``validate_cycle`` -- too dear for the install path)."""
        rep = getattr(getattr(record, 'meta', None), 'report', None)
        if rep is None:
            return ''
        plan = getattr(record, 'plan', None)
        own = None
        if plan is not None and hasattr(plan, 'hand_rev'):
            own = self._own_hand_peak_acc(plan, splice_k)
        if own is None:
            own = float(rep.peak_hand_acc_rps2)
        lim = self._limits

        def pct(v, lim_v):
            return 100.0 * float(v) / float(lim_v) if float(lim_v) > 0.0 else float('nan')

        return (', peaks hand acc %.0f rev/s^2 (%.1f%% of %.0f), leg vel %.1f%% '
                'acc %.1f%%, buffer max hand acc %.0f rev/s^2'
                % (own, pct(own, lim.hand_acc_limit_rps2),
                   float(lim.hand_acc_limit_rps2),
                   pct(rep.peak_leg_vel_mmps, lim.leg_vel_mmps),
                   pct(rep.peak_leg_acc_mmps2, lim.leg_acc_mmps2),
                   float(rep.peak_hand_acc_rps2)))

    # ═══════════════════════════════════════════════════════════
    # Status + diagnostics (5 Hz)
    # ═══════════════════════════════════════════════════════════

    def _gc_probe_tick(self):
        """BUG-58: drain the GC probe and log it (1 Hz timer; probe on only)."""
        s = self._gc_probe.summary()
        line = _gc_probe_mod.format_summary('trajectory_node', s,
                                            self._gc_probe.state())
        # DEBUG: recorded in launch.log and the bag's /rosout, hidden on the operator's
        # screen (owner, 2026-11-22). A pause over WARN_PAUSE_MS still prints as a WARN.
        self.get_logger().debug(line)
        if s['max_ms'] > _gc_probe_mod.WARN_PAUSE_MS:
            self.get_logger().warning(line)

    def _log_slow_ticks(self):
        """Log the worst emitter tick over 20 ms since the last status tick (one
        line, INFO, throttled to 1 per second). Executor thread: the emitter only
        appends to a deque, it never logs."""
        ti = self._tick_ins
        if ti is None:
            return
        batch = ti.drain_slow()
        if not batch:
            return
        now = time.perf_counter()
        if now - self._slow_tick_log_t < 1.0:
            return
        self._slow_tick_log_t = now
        rec = _eti.worst(batch)
        wake_epoch = time.time() - (now - rec.wake_pc)
        self.get_logger().info(_eti.format_slow(rec, len(batch), wake_epoch))

    def _stall_watchdog_start(self) -> None:
        """Start the stall watchdog when ``stall_watchdog`` is true, with the
        emitter loop as its heartbeat (the same tool as teensy_bridge_node's
        BUG-129 watchdog; stacks to ``temp/logs/stall_trajectory_node_*.txt``).
        Never raises: a diagnostic that fails to start logs one WARN."""
        if not bool(self.get_parameter('stall_watchdog').value):
            return
        try:
            from jugglebot.stall_watchdog import StallWatchdog
            out_dir = str(self.get_parameter('stall_watchdog_dir').value or '')
            if not out_dir:
                import teensy_link as _tl
                root = os.path.dirname(os.path.dirname(os.path.abspath(_tl.__file__)))
                out_dir = os.path.join(root, 'temp', 'logs')
            self._stall_wd = StallWatchdog(
                out_dir, 'trajectory_node',
                timeout_s=float(self.get_parameter('stall_watchdog_timeout_s').value),
                heartbeat=self._emit_hb_age_s,
                log_warn=lambda m: self.get_logger().warning(m)).start()
            self.get_logger().info(
                f'stall watchdog on: timeout {self._stall_wd.timeout_s * 1e3:.0f} ms, '
                f'stacks to {self._stall_wd.out_dir} (emitter loop heartbeat)')
        except Exception as e:  # noqa: BLE001
            self._stall_wd = None
            self.get_logger().warning(f'stall watchdog not started: {e!r}')

    def _publish_status(self):
        # Non-blocking worker health (reap a dead / kill a hung worker, take
        # READY); never raises into the status timer.
        self._segment_solver.poll_health()
        with self._plan_lock:
            plan = self._active_plan
            t0 = self._plan_t0
            streaming = self._streaming and self._seeded
            seq = self._seq
        remaining = 0.0
        kind = 'none'
        if plan is not None and t0 is not None:
            tau = time.perf_counter() - t0
            remaining = max(0.0, plan.total_duration - tau)
            kind = plan.kind

        gap_ms = self._max_emit_gap_s * 1e3
        ti = self._tick_ins
        win = ti.drain_window() if ti is not None else None
        if gap_ms > EMIT_GAP_WARN_MS:
            self.get_logger().warning(
                'emitter wake gap %.0f ms over the last window (firmware '
                'STOPs the Hand lane past ~%.0f ms, the legs past ~%.0f ms, '
                'at the configured frame depth of %d Knots); the '
                'stream is being stalled by '
                'something on this box' % ((gap_ms,) + _cover_text.lane_covers_ms(
                    int(hw.JB_TRAJ_FRAME_KNOTS)) + (int(hw.JB_TRAJ_FRAME_KNOTS),))
                + ' [' + (_eti.format_window(win) if win is not None
                          else 'tick instruments off') + ']')
        n_cu = self._emit_catch_ups
        if n_cu != self._emit_catch_ups_seen:
            # A caught-up tick is a late one: say so even when the wake gap
            # stayed under the WARN line (catch-up shortens the gap it fixes).
            self.get_logger().warning(
                'emitter caught up %d overdue grid frame(s) over the last '
                'window (%d since start; emit_catch_up on): each went out late '
                'on its own grid stamp [%s]' % (
                    n_cu - self._emit_catch_ups_seen, n_cu,
                    _eti.format_window(win) if win is not None
                    else 'tick instruments off'))
            self._emit_catch_ups_seen = n_cu
        self._log_slow_ticks()
        msg = TrajectoryStatus()
        msg.streaming = bool(streaming)
        msg.mode = self._current_mode
        msg.plan_kind = kind
        msg.plan_time_remaining_s = float(remaining)
        msg.seq = int(seq)
        msg.max_emit_gap_ms = float(gap_ms)
        msg.last_rejection = self._last_rejection
        # C-LEVEL-1 observability: the loaded correction is otherwise invisible
        # on every topic, so nothing downstream can tell a levelled node from one
        # that lost its correction to a relaunch. Publishing the boolean (never
        # the matrix) is deliberate — a consumer handed the matrix would be one
        # step from re-applying it, which is the mirror bug the contract forbids.
        msg.gravity_correction_loaded = bool(self._gravity_correction_loaded)
        # C-LEVEL-2 observability: "is a calibration LOADED, and WHICH one".
        # Loaded, not applied: while gravity_correction_loaded is false the map
        # is dormant (_active_tilt_map returns None and ingest applies identity),
        # so "applied" is the CONJUNCTION of both booleans, read together.
        # Two fields, not one, because the boolean alone cannot tell an operator
        # that the map they just captured is the map the node is applying — the
        # Phase-3 tool writes the file, calls trajectory/reload_tilt_map and then
        # reads this version back to confirm. Nothing gates on either field: the
        # map is a refinement, and REJECTED_NOT_LEVELLED still keys on
        # gravity_correction_loaded alone (C-LEVEL-2 § "why it is not a gate").
        # The version is '' whenever no map is loaded; a non-empty version with
        # gravity_correction_loaded=false names a loaded-but-dormant map.
        msg.tilt_map_loaded = bool(self._tilt_map_loaded)
        msg.tilt_map_version = str(self._tilt_map_version)
        # LIVE sitting limits (frozen-dataclass reference; atomic swap in
        # _svc_set_limits, so a lock-free read is a coherent triple). Consumers
        # (toss reach bound) must judge against what the feasibility gate will
        # actually enforce, not a module copy of the YAML default.
        limits = self._limits
        msg.leg_vel_limit_mmps = float(limits.leg_vel_mmps)
        msg.leg_acc_limit_mmps2 = float(limits.leg_acc_mmps2)
        msg.leg_jerk_limit_mmps3 = float(limits.leg_jerk_mmps3)
        # FEAT-77: the release shape every segment is planned with now (the
        # one source; skill_node latches it at goal accept for nomination).
        # hasattr: a jugglebot rebuilt against a stale jugglebot_interfaces
        # publishes without it (skill_node then reads '' = the module default).
        if hasattr(msg, 'release_acc_step'):
            msg.release_acc_step = _release_acc_step_wire(self._segment_cfg)
        # Unified-cycle discriminator. Keyed on the ACTIVE PLAN's type, not on the
        # `_cycle` record: the record says "a cycle was installed", the plan says
        # "a cycle is streaming", and the second is the one a consumer asking "is
        # the hand on the wire" needs. `plan_kind` cannot answer it — CyclePlan.kind
        # is deliberately 'move'.
        is_cycle = isinstance(plan, CyclePlan)
        msg.cycle_active = bool(is_cycle)
        msg.cycle_plan_wall_ms = float(self._cycle_plan_wall_ms)
        msg.cycle_hand_peak_rev = (float(np.max(plan.hand_rev))
                                   if is_cycle else 0.0)
        msg.cycle_hand_peak_vel_rps = (float(np.max(np.abs(plan.hand_vel_rps)))
                                       if is_cycle else 0.0)
        # The FSM-era supersede-cliff alarm (`_check_supersede_deadline`) was
        # retired at R4, 2026-09-24: it watched `trajectory/plan_cycle`'s ring for
        # a release-terminal plan streamed past its deadline, and every segment
        # `install_segment` installs is rest-terminal by construction (plan § 0),
        # so the cliff it guarded against cannot occur on the segment path. The
        # field stays on the wire (retired, not removed) for schema stability;
        # it always reads 0.0 now.
        msg.cycle_supersede_deadline_s = 0.0
        self.status_pub.publish(msg)

        # Live COMMANDED platform position (see the publisher's comment in
        # __init__). Published ONLY while seeded+streaming: an unseeded node has
        # no commanded pose, and publishing a stale/None-derived one would let a
        # consumer site a throw at a pose the machine is not holding. Silence is
        # the honest signal — the toss's REJECTED_POSE_UNKNOWN reads it as such.
        if streaming:
            # ONE sample feeds both topics, so the Point and the Pose can never
            # disagree about the position (and so a consumer reading the Pose
            # gets position and orientation from the same instant — see the
            # publisher comment in __init__).
            commanded = self._current_state()[0]
            pos = commanded[:3]
            self.commanded_position_pub.publish(
                Point(x=float(pos[0]), y=float(pos[1]), z=float(pos[2])))
            self.commanded_pose_pub.publish(
                Pose(position=Point(x=float(pos[0]), y=float(pos[1]),
                                    z=float(pos[2])),
                     orientation=self._intent_orientation(commanded)))

        # Diagnostics: the last accepted move's measured leg peaks + emitter jitter.
        diag = DiagnosticStatus()
        diag.name = 'trajectory/diagnostics'
        diag.hardware_id = 'trajectory_node'
        diag.level = DiagnosticStatus.OK if streaming else DiagnosticStatus.WARN
        diag.message = 'streaming' if streaming else 'idle'
        lim = self._limits
        diag.values = [
            # Gate-PREDICTED peaks of the ACTIVE plan (fine-sampled report). Holds,
            # go_home, graceful stops and guard descents install WITHOUT a report;
            # `_install` clears these, so those installs publish 0.0 — "no prediction
            # for this plan", never the superseded plan's numbers under a newer
            # `move_seq`. See the `_last_peak_*` note in __init__.
            KeyValue(key='peak_leg_vel_mmps',
                     value=f'{self._last_peak_vel_mmps:.1f}'),
            KeyValue(key='peak_leg_acc_mmps2',
                     value=f'{self._last_peak_acc_mmps2:.1f}'),
            KeyValue(key='peak_leg_jerk_mmps3',
                     value=f'{self._last_peak_jerk_mmps3:.0f}'),
            # REALIZED peaks tracked from the emitted knots of the active plan
            # (Phase 4 ramp observability; reset per move).
            KeyValue(key='realized_peak_leg_vel_mmps',
                     value=f'{self._run_peak_vel_mmps:.1f}'),
            KeyValue(key='realized_peak_leg_acc_mmps2',
                     value=f'{self._run_peak_acc_mmps2:.1f}'),
            KeyValue(key='realized_peak_leg_jerk_mmps3',
                     value=f'{self._run_peak_jerk_mmps3:.0f}'),
            # Current sitting limits, so /diagnose computes headroom without the YAML.
            KeyValue(key='limit_leg_vel_mmps', value=f'{lim.leg_vel_mmps:.1f}'),
            KeyValue(key='limit_leg_acc_mmps2', value=f'{lim.leg_acc_mmps2:.1f}'),
            KeyValue(key='limit_leg_jerk_mmps3', value=f'{lim.leg_jerk_mmps3:.0f}'),
            # A/B arm the active plan belongs to (0.0 = lean off / hold).
            KeyValue(key='lean_gain', value=f'{self._lean_gain_active:.2f}'),
            # Per-move install counter — the /diagnose summariser segments moves on a
            # change here, since plan_kind stays 'move' across back-to-back moves.
            KeyValue(key='move_seq', value=str(self._move_seq)),
            KeyValue(key='max_emit_gap_ms', value=f'{gap_ms:.1f}'),
            KeyValue(key='plan_kind', value=kind),
            # Chase-follower observability (chase-clamp rewrite): last chase progress
            # fraction, the consecutive-reject streak, whether the escalation stop is
            # latched, and the worst post-publish follow-block cost over this window
            # (C3 — must stay far under the ~117 ms decay→sprint threshold).
            KeyValue(key='chase_alpha', value=f'{self._last_alpha:.3f}'),
            KeyValue(key='consecutive_rejects',
                     value=str(self._follower.consecutive_rejects)),
            KeyValue(key='escalation_stop',
                     value='1' if self._escalation_stop else '0'),
            KeyValue(key='follow_block_max_ms',
                     value=f'{self._max_follow_block_s * 1e3:.1f}'),
        ]
        self.diagnostics_pub.publish(diag)

        # Feedforward leg torques on leg_torques_diagnostic (TRUE Nm, extension-
        # positive) — a 5 Hz sample of the 40 Hz wire truth stashed by the emitter.
        # Gated on `streaming` (== _streaming AND _seeded, snapshotted above) AND a
        # real emitted frame (_last_torque_Nm is not None): no stale torques leak
        # after streaming stops, and nothing publishes before the first frame. When
        # the FF master flag is off the emitter stashes exact zeros — publishing
        # those is correct and desirable (it proves the producer→wire chain is live).
        torque = self._last_torque_Nm     # GIL-atomic read of the emitter's stash
        if streaming and torque is not None:
            torque_msg = Float64MultiArray()
            torque_msg.data = [float(v) for v in torque]
            self.leg_torques_pub.publish(torque_msg)

        # Reset the per-200ms windows each publish.
        self._max_emit_gap_s = 0.0
        self._max_follow_block_s = 0.0

    # ═══════════════════════════════════════════════════════════
    # Shutdown
    # ═══════════════════════════════════════════════════════════

    def on_shutdown(self):
        self.get_logger().info("Shutting down trajectory_node...")
        # Worker first: STOP -> SIGTERM -> SIGKILL, bounded (~1 s), so no
        # orphaned planner outlives the node.
        self._segment_solver.close()
        self._emit_stop.set()
        if self._emit_thread is not None and self._emit_thread.is_alive():
            self._emit_thread.join(timeout=1.0)
        if self._stall_wd is not None:
            self._stall_wd.stop()


#: BUG-96: bound on main()'s wait for the emitter thread's bind verdict.
_BIND_WAIT_S = 3.0


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryNode()
    # BUG-96: the emitter thread starts inside the constructor and binds :5557
    # asynchronously. Wait (bounded) for its verdict so the check below is
    # deterministic. On timeout we PROCEED: a hung bind must not hang startup,
    # and the executor is built inside the try/finally and the flag is
    # re-checked after spin, so a late failure still cleans up and exits 1.
    if node._emit_thread is not None:
        node._emit_bind_done.wait(timeout=_BIND_WAIT_S)
    # A failed bind has shut the context down; constructing an executor on it
    # raises. Clean up (closes the segment-solver worker) and exit 1 instead.
    if node.emitter_bind_failed:
        try:
            node.on_shutdown()
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        sys.exit(1)
    # ── MultiThreadedExecutor, for exactly one callback ───────────────────────
    # `trajectory/hold` is on a reentrant group; everything else shares the
    # default MUTUALLY-EXCLUSIVE group and therefore keeps today's serialisation
    # exactly. Two threads is what that needs: one running the serialized group,
    # one free to take the hold.
    #
    # CONTROL-SYSTEM IMPLICATIONS, because this is a real-time path:
    #  * the 40 Hz EMITTER IS UNAFFECTED. It is its own thread (`_emit_loop`),
    #    started in the constructor, and does not run on the executor at all — so
    #    the wire keeps streaming the installed plan through any callback, exactly
    #    as it did under `spin`.
    #  * ORDERING between the serialized callbacks is unchanged: timers,
    #    subscriptions, `plan_cycle` and the other services still cannot interleave
    #    with each other, so no shared-state invariant that held under `spin` is
    #    weakened. Only hold-vs-solve is newly concurrent, and that pair is
    #    covered by `_plan_lock` plus the install epoch.
    #  * GIL CONTENTION is the real cost and it is bounded. A hold is
    #    `build_hold` + `_install` — no QP, no `validate_cycle` — measured ~47 ms
    #    alone. Running it beside a numpy-heavy solve stretches it, because numpy
    #    releases the GIL only inside its own C kernels and the solve is a dense
    #    run of small calls. MEASURED (2026-09-07, this Jetson): see the
    #    `test_a_hold_preempts_an_in_flight_solve` docstring for the numbers and
    #    the bound the test asserts. The comparison that matters is not
    #    "hold alone" but "hold now vs hold after the whole solve", and the whole
    #    solve is 387 ms idle / 1.06 s loaded.
    try:
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    except Exception:  # noqa: BLE001
        # A bind failure that landed after the verdict wait (timeout path) kills
        # the context under the executor: that is the bind failure, exit 1.
        if not node.emitter_bind_failed:
            raise
        # Swallowed on purpose, but never silently: log the cause (the node's
        # logger is still alive here; destroy_node() runs in the finally below).
        tb = traceback.format_exc()
        try:
            node.get_logger().error(
                "trajectory_node: exception after the :5557 bind failure "
                "(exiting 1 for the bind failure):\n" + tb)
        except Exception:  # noqa: BLE001
            traceback.print_exc()
    finally:
        node.on_shutdown()
        node.destroy_node()
        if rclpy.ok():   # the SIGINT handler may already have shut the context
            rclpy.shutdown()
    if node.emitter_bind_failed:
        sys.exit(1)


if __name__ == '__main__':
    main()
