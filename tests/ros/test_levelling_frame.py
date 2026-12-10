"""Bypass guard for contract C-LEVEL-1 — `ros_ws/docs/levelling_frame.md`.

The gravity-levelling correction must be applied **exactly once per external
pose** and to **no** derived pose. The bug this file exists to prevent is not a
wrong number: it is an *incomplete enumeration* of the surfaces a pose can enter
through. Four of the six external ingest surfaces were uncorrected before
2026-07-25, and the sixth (`timed_target(hold_after=False)`'s neutral return
target) was found only by the Phase 0 audit — a per-surface behavioural test
could never have caught it, because that surface was *never exercised*.

So this file has two halves, and the structural half is the load-bearing one:

**Structural** (`ast.parse` only — the sources are read, never imported, so this
half needs no ROS mocking at all): freeze the set of planner entries and the set
of `levelling` call sites as data, keyed on the **pose-bearing arguments** of
each call. A new planner entry, a new pose-bearing argument on an existing entry,
a planner entry in a new module, or a `levelling` application inside a new
function all fail until the author adds a row and *declares* its E/D
classification.

**Behavioural**: with a non-identity correction installed, drive each surface and
assert on the **installed plan** — never on a message field or a log string —
because the placement decision's whole justification is *plan == emitted ==
gated*, and count the applications per row, because a final-rotvec equality check
cannot distinguish "corrected once" from "corrected, re-corrected, and
accidentally un-corrected".

Why the manifest key is what it is
----------------------------------
`build_timed(state, target, twist, lead, limits, geom, hold_after=…,
neutral_pose=neutral)` is **one** call node carrying **two** independent external
poses (E4's target and E6's neutral). A key of (enclosing function, *the* target
argument) is byte-identical with and without `neutral_pose=`, so it is
structurally blind to the entire E6 class. `build_catch` accepts `neutral_pose`
too, so a one-line future change to `_plan_and_install_catch` would add a
*seventh* external ingest inside an existing call — under the collapsed key every
assertion here would still pass while the post-catch return parked at plan-frame
`rx = 0`. Hence: pose-bearing arguments, **plural**, per entry.

The manifest also spans more than one module, and the module set is discovered
rather than hard-coded: `follower.py` owns two planner entries, so an AST pass
over `trajectory_node.py` alone could never equal the thing it freezes.
(`mpc_bridge_node.py` owned three entries until 2026-09-01, when it was removed
with the MPC chain.)

Never key on line numbers: a line-numbered manifest becomes a maintenance tax and
gets deleted the first time an unrelated edit shifts the file — which would
silently remove the whole guard.
"""

from __future__ import annotations

import ast
import os
from collections import Counter
from typing import NamedTuple

import numpy as np
import pytest

from geometry_msgs.msg import Point, Pose, Quaternion, Vector3
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import Trigger
from jugglebot_interfaces.msg import (
    MotorStateSingle,
    PlatformPoseCommand,
    RobotState,
)
from jugglebot_interfaces.srv import GoToPose, TimedTarget

import jugglebot.hardware_config as hw
from jugglebot.motion import levelling
from jugglebot.motion.ik_solver import leg_lengths_to_pose, rot_matrix_to_rotvec
from jugglebot.trajectory_node import TrajectoryNode

# The offset published during the 2026-07-25 15:17:48 self-toss session.
_SESSION_OFFSET = (0.013592347421588673, 0.001207157476773584)
_ACTIVATE_REV = list(hw.JB_OP_ACTIVATE_POSITION_REVS)

# The tilt-through-seat rate the 2026-07-25 session RAN AT — a capture record, not
# a mirror of a live constant, and deliberately NOT read from
# `planner._CATCH_TILT_THROUGH_RATE_RADPS`. That constant shipped to 0.0 on
# 2026-07-26 (the builder manufactures no motion); reading it here would rebuild
# the "pre-fix" counterfactuals below as zero-rate plans, and the closed forms they
# pin (0.789132 °/s of slope, the −1.078408° settle, the 0.300803° residual) would
# silently become assertions that 0 == 0. Those numbers came off a bag; they are
# frozen at the rate the bag was recorded under.
_PRE_FIX_SEAT_RATE_RADPS = 0.07


def _set_seat_rate(monkeypatch, rate=_PRE_FIX_SEAT_RATE_RADPS):
    """Restore a non-zero MANUFACTURED through-seat rate for one test.

    Patches the MODULE CONSTANT, never `tilt_through_rate_radps=`: the kwarg takes
    C-CATCH-1's deliberately-unbounded requested branch, and `_plan_and_install_catch`
    (correctly) never passes it — so the constant is the only route by which the
    node's own catch path can produce a seat at all. Needed wherever a test's claim
    is about the seat's EXISTENCE or AIM, because at the shipped 0.0 rate
    `build_catch` gates the whole seat block on `rate > 0.0` and every such claim
    degenerates into a true-of-any-catch statement.
    """
    from jugglebot.motion.trajectory import planner as _planner
    monkeypatch.setattr(_planner, '_CATCH_TILT_THROUGH_RATE_RADPS', float(rate))
    return float(rate)


_PKG_DIR = os.path.join(
    os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
    'ros_ws', 'src', 'jugglebot', 'jugglebot')


# ══════════════════════════════════════════════════════════════════
# Structural half — the AST manifest
# ══════════════════════════════════════════════════════════════════

# Pose-bearing arguments per planner entry, as (manifest label, keyword name,
# positional index). ``None`` for the index means keyword-only at the call sites
# we care about. Entries with an empty tuple carry no pose at all (they are
# seeded from the live state) — listing them is deliberate: an omitted callee
# would silently drop out of the manifest instead of failing.
#
# ``self._plan_and_install_timed`` / ``_plan_and_install_catch`` are included
# even though they are not `planner` functions, because they are where the node's
# EXTERNAL pose arguments are still visible. Inside them the argument is a bare
# local (``target``, ``neutral``), which carries no evidence of the frame; at the
# call site E6 reads ``self._corrected_neutral_pose()``, so reverting it to the
# uncorrected ``self._neutral_pose`` fires this test immediately.
_POSE_BEARING_ARGS = {
    'planner.build_move': (('target_pose', 'target_pose', 1),),
    'planner.build_follow': (('target_pose', 'target_pose', 1),),
    'planner.build_timed': (('target_pose', 'target_pose', 1),
                            ('neutral_pose', 'neutral_pose', None)),
    # `planner.build_catch` and `self._plan_and_install_catch` were REMOVED from
    # this dict at R4 (2026-09-24, the FSM deletion): `_plan_and_install_catch`
    # and its caller `_on_dynamic_target` no longer exist on `TrajectoryNode`, so
    # the live-package AST scan (`_walk_package`, production code only) never
    # produces a `planner.build_catch` call again — `build_catch` has NO live
    # production caller (see `motion/skills/INVARIANTS.md` row I-PLAN-7) and is
    # retained ONLY as this contract's direct test vehicle (see the behavioural
    # half below, e.g. `_positioned_then_catch`). A row here with no matching
    # scan hit is exactly the "missing" failure `test_planner_entry_manifest_is_
    # exhaustive` exists to catch, so keeping a dead key would defeat the guard
    # it is meant to serve. The general principle it illustrated — pose-bearing
    # arguments, PLURAL, per call node — still lives in `build_timed`'s E4+E6 row
    # below, which is still live.
    'planner.build_return_to_neutral': (('neutral_pose', 'neutral_pose', 1),),
    'planner.build_hold': (),
    'planner.build_graceful_stop': (),
    'self._follower.follow': (('target_pose', 'target_pose', 1),),
    'self._plan_and_install_timed': (('target_pose', None, 0),
                                     ('neutral_pose', 'neutral', None)),
}

# Every planner entry in the live ROS package, with its C-LEVEL-1 classification.
#   E = external pose ⇒ corrected exactly once at ingest
#   D = derived (measurement or an existing plan) ⇒ never corrected
# Duplicated rows are intentional where one function makes the same call twice —
# the comparison is a multiset, so losing or gaining a call fires.
_PLANNER_MANIFEST = (
    # file, enclosing scope, callee, pose args, class, note
    #
    # The D9 row for `motion/trajectory/catch_reach.py::catch_reach_verdict`
    # (the pre-throw reach feasibility probe, 2026-08-29) was removed at R4
    # (2026-09-24, census_fsm_deletion.md Cluster A): `catch_reach.py`'s only
    # production caller, `reload_coordinator_node.py` (the FSM's Tier-8b
    # pre-throw gate), was deleted in the same commit, so the module lost its
    # production `planner.build_catch` entry. Its needed body was ported back
    # into `tools/probes/displaced_reach_frontier.py` (its only remaining
    # caller) as a measurement, not a command, so it carries no C-LEVEL-1
    # classification any more — this manifest only tracks LIVE package entries.
    ('motion/trajectory/follower.py', 'TargetFollower.follow',
     'planner.build_follow', (('target_pose', 'chase.pose'),), 'D',
     'D8 — the chased pose, derived from the already-corrected E1 target'),
    ('motion/trajectory/follower.py', 'TargetFollower.follow',
     'planner.build_graceful_stop', (), 'D',
     'A2 stop, seeded from the live state'),
    ('trajectory_node.py', 'TrajectoryNode._build_descent_plan',
     'planner.build_follow', (('target_pose', 'target'),), 'D',
     'D3/D4 — target is the FK of the live encoder'),
    ('trajectory_node.py', 'TrajectoryNode._build_descent_plan',
     'planner.build_follow', (('target_pose', 'target'),), 'D',
     'D3/D4 — the decel-then-descend fallback, same measured target'),
    ('trajectory_node.py', 'TrajectoryNode._build_descent_plan',
     'planner.build_graceful_stop', (), 'D', 'in-place decel before the descent'),
    ('trajectory_node.py', 'TrajectoryNode._follower_tick',
     'planner.build_graceful_stop', (), 'D', 'D7 — follower input-loss stop'),
    ('trajectory_node.py', 'TrajectoryNode._follower_tick',
     'self._follower.follow', (('target_pose', 'target_tuple[0]'),), 'E',
     'E1 — already corrected in _on_platform_pose; the follower must not re-correct'),
    ('trajectory_node.py', 'TrajectoryNode._install_graceful_stop',
     'planner.build_graceful_stop', (), 'D', 'D5 — mode-exit / arm-latch-edge stop'),
    # E2 (`_on_dynamic_target` -> `self._plan_and_install_catch` -> `planner.
    # build_catch`) was REMOVED here at R4 (2026-09-24, the FSM deletion):
    # `_on_dynamic_target`, `_plan_and_install_catch`, `_catch_target_from_msg`
    # and `_svc_arm_catch` were all deleted from `TrajectoryNode` (the skill
    # stack's `_svc_install_segment` is the node's only cycle-install path now —
    # see its docstring). `planner.build_catch` has no live production caller
    # left (`motion/skills/INVARIANTS.md` row I-PLAN-7) and is exercised only as
    # this contract's direct test vehicle below.
    ('trajectory_node.py', 'TrajectoryNode._plan_and_install_timed',
     'planner.build_timed',
     (('target_pose', 'target'), ('neutral_pose', 'neutral')), 'E',
     'E4 + E6 — ONE call, TWO external poses; both corrected at their call site'),
    ('trajectory_node.py', 'TrajectoryNode._retry_pending_stop',
     'planner.build_graceful_stop', (), 'D', 'D6 — pending-stop retry'),
    ('trajectory_node.py', 'TrajectoryNode._seed_hold_from',
     'planner.build_hold', (), 'D', 'D1 — FK telemetry seed'),
    ('trajectory_node.py', 'TrajectoryNode._svc_go_home',
     'planner.build_return_to_neutral',
     (('neutral_pose', 'self._corrected_neutral_pose()'),), 'E',
     'E5 — the neutral constant, corrected AT USE'),
    ('trajectory_node.py', 'TrajectoryNode._svc_go_to_pose',
     'planner.build_move', (('target_pose', 'target'),), 'E',
     'E3 — corrected in _pose_from_msg'),
    ('trajectory_node.py', 'TrajectoryNode._svc_hold',
     'planner.build_hold', (), 'D', 'D2 — seed only'),
    ('trajectory_node.py', 'TrajectoryNode._svc_timed_target',
     'self._plan_and_install_timed',
     (('target_pose', 'target'),
      ('neutral_pose', 'None if hold_after else self._corrected_neutral_pose()')),
     'E', 'E4 + E6 at the surface — the neutral is corrected AT USE, never at '
          'construction (a stored corrected constant double-applies on the next '
          'offset)'),
)

# Every call into `jugglebot.motion.levelling` from the live ROS package, with
# WHAT KIND of call it is. There are three kinds and the distinction is the
# guard's, not decoration:
#
#   `store`  — once per `/gravity_offset` MESSAGE. `correction_from_offset` /
#              `identity_correction` in a subscriber or a constructor.
#   `build:` — once per EXTERNAL POSE, at ingest. `correction_for_pose`
#              (C-LEVEL-2) reads the residual map at that pose's uncorrected
#              x/y, so unlike a `store` it must run per pose and cannot be
#              hoisted to the offset callback.
#   `apply:` — once per external pose, at ingest. `correct_pose` /
#              `apply_gravity_correction` compose the built correction into the
#              pose's rotation.
#
# `correction_for_pose` was added by Phase 2 of
# `plans/archived/tilt-calibration-grid.md`. Declaring it `store` would have been
# the one-word fix and would have silently retired the per-message vs per-pose
# distinction this manifest exists to hold — a `build` hoisted to the offset
# callback compiles, passes every behavioural test that uses ONE pose, and
# applies the home node's residual to the whole workspace.
_LEVELLING_MANIFEST = (
    ('trajectory_node.py', 'TrajectoryNode.__init__',
     'levelling.identity_correction', 'store'),
    # E2 (`_catch_target_from_msg` -> `correction_for_pose`/`correct_pose`) was
    # REMOVED here at R4 (2026-09-24) along with the method itself — see the
    # matching note in `_PLANNER_MANIFEST`.
    ('trajectory_node.py', 'TrajectoryNode._corrected_neutral_pose',
     'levelling.correction_for_pose', 'build:E5+E6'),
    ('trajectory_node.py', 'TrajectoryNode._corrected_neutral_pose',
     'levelling.correct_pose', 'apply:E5+E6'),
    ('trajectory_node.py', 'TrajectoryNode._on_gravity_offset',
     'levelling.correction_from_offset', 'store'),
    # `level_trim_deg` (2026-10-04, R5 sitting 3): the operator trim is ADDED
    # to the raw wire offset BEFORE the one negation `correction_from_offset`
    # performs -- a `store`-class ingest, once per /gravity_offset message
    # (`offset_with_trim`), and once more when the parameter itself changes
    # (`_apply_level_trim_param` re-derives the stored correction from the
    # retained raw offset, so a live `ros2 param set` lands without waiting
    # for a re-publish). `validate_trim_deg` is the range check (|trim| <=
    # 1 deg, else WARN and zero). None of them is a per-pose build or apply.
    ('trajectory_node.py', 'TrajectoryNode._on_gravity_offset',
     'levelling.offset_with_trim', 'store'),
    ('trajectory_node.py', 'TrajectoryNode._apply_level_trim_param',
     'levelling.validate_trim_deg', 'store'),
    ('trajectory_node.py', 'TrajectoryNode._apply_level_trim_param',
     'levelling.offset_with_trim', 'store'),
    ('trajectory_node.py', 'TrajectoryNode._apply_level_trim_param',
     'levelling.correction_from_offset', 'store'),
    ('trajectory_node.py', 'TrajectoryNode._on_platform_pose',
     'levelling.correction_for_pose', 'build:E1'),
    ('trajectory_node.py', 'TrajectoryNode._on_platform_pose',
     'levelling.correct_pose', 'apply:E1'),
    ('trajectory_node.py', 'TrajectoryNode._pose_from_msg',
     'levelling.correction_for_pose', 'build:E3+E4'),
    ('trajectory_node.py', 'TrajectoryNode._pose_from_msg',
     'levelling.correct_pose', 'apply:E3+E4'),
    # THE one EGRESS (C-LEVEL-1.E, 2026-08-23). Everything above is a pose coming
    # IN; this is the single surface that publishes a commanded pose in the frame
    # external callers speak, so a consumer can compare it against its own
    # REQUEST without re-deriving the correction. It builds for the pose it
    # inverts, exactly as an ingest does — see `_EGRESS_FUNCS`.
    ('trajectory_node.py', 'TrajectoryNode._intent_orientation',
     'levelling.correction_for_pose', 'build:E7'),
    ('trajectory_node.py', 'TrajectoryNode._intent_orientation',
     'levelling.uncorrect_pose', 'egress:E7'),
    # ── E8 — the UNIFIED CYCLE (2026-09-06) ──────────────────────────────────
    # The first surface whose build and apply sit in DIFFERENT modules, and the
    # reason is structural rather than convenient: a cycle has no pose coming in
    # to correct. It has a gravity-referenced GOAL and a plan-frame SEED, and the
    # frames only meet inside `unified_cycle._realize`, where the tilt SERIES is
    # built. So `trajectory_node` builds the correction at the seed (once per
    # cycle, keyed on the seed's x/y like every other ingest) and hands it to the
    # planner on `CycleState.levelling_correction`; `_realize` un-corrects the
    # seed pin into the gravity frame, schedules, and re-expresses the finished
    # series into the plan frame before `decompose`. `_CARRIED_BUILDS` below is
    # what keeps the build↔apply obligation enforceable across that boundary.
    ('trajectory_node.py', 'TrajectoryNode._cycle_start_state',
     'levelling.correction_for_pose', 'build:E8'),
    # I-LEVEL-4 (2026-12-06): a human_catch REST's frame, built at the
    # platform x/y the REST ends at (its rest Site) instead of at its seed,
    # carried on `RestTerminal.site_frame` to the same `_realize` apply.
    ('trajectory_node.py', 'TrajectoryNode._rest_site_frame',
     'levelling.correction_for_pose', 'build:E8'),
    ('motion/unified_cycle.py', '_tilt_to_gravity',
     'levelling.uncorrect_pose', 'egress:E8'),
    ('motion/unified_cycle.py', '_tilts_to_plan',
     'levelling.correct_pose', 'apply:E8'),
)

_APPLY_FUNCS = frozenset(
    {'levelling.correct_pose', 'levelling.apply_gravity_correction'})
_BUILD_FUNCS = frozenset({'levelling.correction_for_pose'})
# The EGRESS direction (C-LEVEL-1.E). It is NOT an apply — it composes the
# INVERSE — but it carries the same obligation: an egress that inverted the
# stored C-LEVEL-1 offset while the ingests apply a C-LEVEL-2 per-pose correction
# would leave a residual exactly equal to the map's contribution, silently, on
# the one surface whose whole job is answering "are these two poses the same".
_EGRESS_FUNCS = frozenset({'levelling.uncorrect_pose'})
_STORE_FUNCS = frozenset(
    {'levelling.correction_from_offset', 'levelling.identity_correction',
     # `level_trim_deg` (2026-10-04): both run on the raw wire OFFSET, once
     # per message or per parameter change, before the one negation -- a
     # store-class ingest, never a per-pose build or apply.
     'levelling.offset_with_trim', 'levelling.validate_trim_deg'})

# An apply/egress whose correction is BUILT in another scope and CARRIED to it,
# mapped to the scope that must do the building. Added 2026-09-06 for E8.
#
# WHY THIS IS NOT A HOLE IN `test_every_apply_has_a_build_in_the_same_scope`.
# That test protects ONE property: no surface may apply the stored C-LEVEL-1
# offset while ignoring the C-LEVEL-2 residual map. Scope-locality was how the
# property was checked, not the property itself — it worked because every ingest
# so far both received a pose and corrected it in one function. E8 cannot: a
# cycle's correction has to be built where the node's offset and map live and
# applied where the tilt series is built, and those are different modules by the
# `motion/` purity rule (see row D9's note — "the answer is to pass it in, not to
# build one inside motion/"). So the pairing is DECLARED instead of inferred, and
# the test still fails if the named builder loses its `correction_for_pose`, if
# the E-numbers disagree, or if a NEW apply appears anywhere without an entry
# here. What it can no longer catch by itself is the correction being mis-routed
# between the two scopes — which is why the behavioural half carries
# `tests/ros/test_unified_cycle_levelling.py`, driving the node end-to-end and
# asserting on the PLAN.
_CARRIED_BUILDS = {
    ('motion/unified_cycle.py', '_tilt_to_gravity'):
        ('trajectory_node.py', 'TrajectoryNode._cycle_start_state'),
    ('motion/unified_cycle.py', '_tilts_to_plan'):
        ('trajectory_node.py', 'TrajectoryNode._cycle_start_state'),
}

# Modules whose members must be reached by ATTRIBUTE access, never bound directly
# by `from <module> import name`. Both AST manifests key on the dotted source name
# (`planner.build_*`, `levelling.*`), and the behavioural counting fixture patches
# `levelling.correct_pose` on the module object — a direct binding defeats all
# three at once, silently. The live package already uses attribute access
# exclusively, so the allow-list below is empty and costs nothing to hold.
_ATTRIBUTE_ONLY_MODULES = frozenset({
    'jugglebot.motion.levelling',
    'jugglebot.motion.trajectory.planner',
})
_DIRECT_IMPORT_ALLOWED: frozenset = frozenset()

# Node state that feeds a planner entry from a DIFFERENT scope than the one that
# wrote it. `_on_platform_pose` corrects E1 and stores it here; `_follower_tick`
# reads it and calls `self._follower.follow`. So a new ingest can reach the
# planner without making any call this file's manifests can see — it only has to
# assign this attribute. Frozen as (scope, source text) so a second writer fails.
_FOLLOWER_TARGET_WRITERS = (
    ('TrajectoryNode.__init__', 'self._follower_target = None'),
    ('TrajectoryNode._on_control_mode', 'self._follower_target = None'),
    ('TrajectoryNode._seed_hold_from', 'self._follower_target = None'),
    ('TrajectoryNode._on_platform_pose',
     'self._follower_target = (target, time.perf_counter())'),
)


def _dotted_name(node):
    """`self._follower.follow` / `planner.build_move` → the dotted source name."""
    parts = []
    while isinstance(node, ast.Attribute):
        parts.append(node.attr)
        node = node.value
    if not isinstance(node, ast.Name):
        return None
    parts.append(node.id)
    return '.'.join(reversed(parts))


class _Collector(ast.NodeVisitor):
    """Collect planner entries and `levelling` call sites from one module."""

    def __init__(self, src: str, rel: str):
        self._src = src
        self._rel = rel
        self._scope: list = []
        self.planner: list = []
        self.levelling: list = []
        self.unknown_planner: list = []
        self.direct_imports: list = []
        self.follower_target_writes: list = []

    def _visit_scope(self, node):
        self._scope.append(node.name)
        self.generic_visit(node)
        self._scope.pop()

    visit_ClassDef = _visit_scope
    visit_FunctionDef = _visit_scope
    visit_AsyncFunctionDef = _visit_scope

    def visit_ImportFrom(self, node):
        if node.module in _ATTRIBUTE_ONLY_MODULES:
            for alias in node.names:
                self.direct_imports.append(
                    (self._rel, node.module, alias.name))
        self.generic_visit(node)

    def visit_Assign(self, node):
        for tgt in node.targets:
            if isinstance(tgt, ast.Attribute) and tgt.attr == '_follower_target':
                seg = ast.get_source_segment(self._src, node)
                self.follower_target_writes.append(
                    ('.'.join(self._scope), ' '.join((seg or '').split())))
        self.generic_visit(node)

    def visit_Call(self, node):
        name = _dotted_name(node.func)
        where = '.'.join(self._scope)
        if name in _POSE_BEARING_ARGS:
            args = []
            for label, kwarg, index in _POSE_BEARING_ARGS[name]:
                seg = None
                if index is not None and len(node.args) > index:
                    seg = ast.get_source_segment(self._src, node.args[index])
                if kwarg is not None:
                    for kw in node.keywords:
                        if kw.arg == kwarg:
                            seg = ast.get_source_segment(self._src, kw.value)
                if seg is not None:
                    args.append((label, ' '.join(seg.split())))
            self.planner.append((self._rel, where, name, tuple(args)))
        elif name is not None and name.startswith('planner.build_'):
            # A planner entry this manifest has never heard of: fail loudly rather
            # than key it with zero pose arguments and quietly under-constrain it.
            self.unknown_planner.append((self._rel, where, name))
        elif name is not None and name.startswith('levelling.'):
            self.levelling.append((self._rel, where, name))
        self.generic_visit(node)


class _Scan(NamedTuple):
    planner: list
    levelling: list
    unknown_planner: list
    direct_imports: list
    follower_target_writes: list


def _walk_package():
    """Parse every live module in the ROS package.

    ``archived/`` is excluded deliberately: it holds two dead copies of the old
    inline transform, neither has a ``console_scripts`` entry and neither is
    imported by any live module. Deleting archived code is a separate concern —
    but counting it as a call site would be simply wrong.
    """
    planner, lev, unknown, direct, follower = [], [], [], [], []
    for root, dirs, files in os.walk(_PKG_DIR):
        dirs[:] = [d for d in dirs if d not in ('__pycache__', 'archived')]
        for fname in sorted(files):
            if not fname.endswith('.py'):
                continue
            path = os.path.join(root, fname)
            with open(path, 'r', encoding='utf-8') as fh:
                src = fh.read()
            collector = _Collector(src, os.path.relpath(path, _PKG_DIR)
                                   .replace(os.sep, '/'))
            collector.visit(ast.parse(src))
            planner += collector.planner
            lev += collector.levelling
            unknown += collector.unknown_planner
            direct += collector.direct_imports
            follower += collector.follower_target_writes
    return _Scan(planner, lev, unknown, direct, follower)


@pytest.fixture(scope='module')
def ast_scan():
    return _walk_package()


def test_no_unknown_planner_entry(ast_scan):
    """A `planner.build_*` this manifest does not know about is a hard failure.

    Otherwise a new planner function would be keyed with an empty pose-argument
    tuple and the guard would under-constrain the very entry it was added for.
    """
    unknown = ast_scan.unknown_planner
    assert unknown == [], (
        "unrecognised planner entry — add it to _POSE_BEARING_ARGS with its "
        f"pose-bearing arguments, then to _PLANNER_MANIFEST: {unknown}")


def test_planner_entry_module_set_is_frozen(ast_scan):
    """Freeze the FILE set, not just the entries.

    An AST pass over `trajectory_node.py` alone would not fire on a planner entry
    added inside `follower.py` (which already owns two), nor on `_svc_go_home`'s
    `build_return_to_neutral` being refactored down into a motion helper.
    """
    planner = ast_scan.planner
    assert {row[0] for row in planner} == {row[0] for row in _PLANNER_MANIFEST}


def test_planner_entry_manifest_is_exhaustive(ast_scan):
    """Every planner entry, keyed on its POSE-BEARING arguments (plural).

    Fails on: a new planner entry; a pose-bearing argument added to an existing
    entry (the E6 class — one call, two external poses); a planner entry in a new
    module; a change to the *source text* of a pose argument, which is what makes
    reverting `self._corrected_neutral_pose()` to `self._neutral_pose` fire here.
    """
    planner = ast_scan.planner
    found = Counter(planner)
    expected = Counter((f, w, c, a) for f, w, c, a, _cls, _note in _PLANNER_MANIFEST)
    assert found == expected, (
        "planner-entry manifest drift — declare the new entry's E/D "
        f"classification in _PLANNER_MANIFEST.\nmissing: {expected - found}\n"
        f"unexpected: {found - expected}")


def test_levelling_call_site_module_set_is_frozen(ast_scan):
    lev = ast_scan.levelling
    assert {row[0] for row in lev} == {row[0] for row in _LEVELLING_MANIFEST}


def test_levelling_call_sites_are_exactly_the_enumerated_ingests(ast_scan):
    """The reverse error: a correction applied inside a DERIVED path.

    That is the mirror bug — an FK-seeded hold already reads the corrected frame,
    so correcting it again doubles the tilt (−0.7788° becomes −1.5576°).
    """
    lev = ast_scan.levelling
    found = Counter(lev)
    expected = Counter((f, w, c) for f, w, c, _kind in _LEVELLING_MANIFEST)
    assert found == expected, (
        "levelling call-site drift.\n"
        f"missing: {expected - found}\nunexpected: {found - expected}")


def test_planner_and_levelling_are_reached_by_attribute_access_only(ast_scan):
    """A direct `from … import name` un-instruments this whole file at once.

    Both manifests above key on the dotted SOURCE name, so a bare `build_move(…)`
    or `correct_pose(…)` matches nothing and is silently dropped — including by
    `test_no_unknown_planner_entry`, whose contract is "a planner entry this
    manifest has never heard of is a hard failure". The behavioural counting
    fixture fails the same way: `monkeypatch.setattr(levelling, 'correct_pose', …)`
    cannot rebind a name already bound into a consumer module's globals, so a
    correction applied through a direct binding counts **zero** applications.

    The two failure modes that then pass green are the two this contract exists to
    prevent: a seventh ingest that omits the correction, and the mirror bug (a
    derived pose corrected a second time, commanding −1.5576° where the platform
    sits at −0.7788°). The live package uses attribute access exclusively, so the
    allow-list is empty; if a direct import is ever genuinely wanted, teach
    `_Collector` the bound name FIRST, then add it here.
    """
    offenders = [row for row in ast_scan.direct_imports
                 if (row[1], row[2]) not in _DIRECT_IMPORT_ALLOWED]
    assert offenders == [], (
        "a direct `from <module> import <name>` defeats both AST manifests and "
        f"the behavioural counting fixture: {offenders}")


def test_follower_target_writers_are_frozen(ast_scan):
    """The one plan-feeding surface a new ingest can reach without any tracked call.

    `_on_platform_pose` corrects E1 and stores it in `self._follower_target`;
    `_follower_tick`, a different scope, reads it and calls the planner. A second
    absolute-pose topic (a GUI pose channel, a re-enabled ZMQ path, a chase topic)
    whose handler assigned this attribute without calling `levelling.correct_pose`
    would add no planner call and no levelling call — so every other assertion in
    this file stays green while the follower commands plan-frame poses and
    `catch/dynamic_target` commands gravity-frame ones. That is the identical "two
    meanings of level in one node" defect, reintroduced under a passing guard.

    Freezing the writer set is the cheap close. It is NOT a general "no new node
    state" guard — see `ros_ws/docs/levelling_frame.md` § "What this guard
    deliberately does not cover".
    """
    assert (Counter(ast_scan.follower_target_writes)
            == Counter(_FOLLOWER_TARGET_WRITERS)), (
        "a new writer of self._follower_target — if it carries an EXTERNAL pose "
        "it must apply levelling.correct_pose and be declared in "
        "_LEVELLING_MANIFEST; then add it here.\n"
        f"found: {ast_scan.follower_target_writes}")


def test_every_application_sits_in_a_declared_ingest_handler():
    """Each callee's declared KIND must match what that callee actually does.

    Four kinds since 2026-08-23, and the vocabulary is closed (see the comment
    above `_LEVELLING_MANIFEST`): `apply:` composes a correction into a pose,
    `egress:` composes its INVERSE (C-LEVEL-1.E — publishing a commanded pose in
    the frame external callers speak), `build:` computes the correction FOR a
    pose (C-LEVEL-2's per-pose map lookup), and `store` caches it once per
    `/gravity_offset` message. A callee declared under the wrong kind is how the
    per-message / per-pose distinction dies quietly.
    """
    for _f, where, callee, kind in _LEVELLING_MANIFEST:
        if callee in _APPLY_FUNCS:
            assert kind.startswith('apply:'), (
                f"{where} applies the correction but is not declared an ingest")
        elif callee in _EGRESS_FUNCS:
            assert kind.startswith('egress:'), (
                f"{where} INVERTS the correction but is not declared an egress")
        elif callee in _BUILD_FUNCS:
            assert kind.startswith('build:'), (
                f"{where} builds a POSE-DEPENDENT correction (C-LEVEL-2) but is "
                f"declared {kind!r}. It is not a 'store': a store runs once per "
                f"/gravity_offset message, this must run once per external pose")
        else:
            assert callee in _STORE_FUNCS and kind == 'store', (
                f"{where}: unexpected callee/kind {callee!r}/{kind!r} — add the "
                f"callee to _APPLY_FUNCS / _BUILD_FUNCS / _STORE_FUNCS and "
                f"declare what it does")


def test_every_apply_has_a_build_in_the_same_scope():
    """An ingest that applies a correction must have BUILT it for that pose.

    This is the C-LEVEL-2 shape of the omission bug C-LEVEL-1 closed. A seventh
    ingest — or a revert of one of the six — that calls
    `levelling.correct_pose(pose, self._gravity_correction)` is a perfectly
    working C-LEVEL-1 application: the platform is still levelled, every
    behavioural test that checks "is the correction applied" still passes, and
    the ONLY symptom is that this one surface silently ignores the calibration
    map while the other five honour it. That is "two meanings of level in one
    node" again, one refinement layer up.

    There is no blanket exception: `mpc_bridge_node`'s B1 was the only one, and
    it went with the MPC chain on 2026-09-01. A build that sits in a DIFFERENT
    scope from its apply must be declared in `_CARRIED_BUILDS` (E8 is the only
    one, and its argument is in `ros_ws/docs/levelling_frame.md`); the pairing is
    then checked through that map, E-number included, rather than skipped.
    """
    builds = {(f, where): kind
              for f, where, callee, kind in _LEVELLING_MANIFEST
              if callee in _BUILD_FUNCS}
    unpaired, mismatched = [], []
    for f, where, callee, kind in _LEVELLING_MANIFEST:
        if callee not in (_APPLY_FUNCS | _EGRESS_FUNCS):
            continue
        pair = _CARRIED_BUILDS.get((f, where), (f, where))
        if pair not in builds:
            unpaired.append((f, where, kind))
        elif builds[pair].split(':', 1)[1] != kind.split(':', 1)[1]:
            mismatched.append((f, where, kind, pair, builds[pair]))
    assert sorted(unpaired) == [], (
        "an ingest applies the levelling correction without building it for "
        "that pose — it is applying the single offset and ignoring the "
        f"C-LEVEL-2 residual map: {sorted(unpaired)}")
    assert sorted(mismatched) == [], (
        "an apply is paired with a build for a DIFFERENT ingest surface — the "
        "correction it applies was built for another pose, which is the "
        f"C-LEVEL-2 keying bug wearing the manifest's own clothes: {mismatched}")


def test_carried_builds_names_only_live_manifest_rows():
    """`_CARRIED_BUILDS` may not outlive the rows it excuses.

    A stale entry is worse than no entry: it silently pre-authorises whatever
    lands at that (file, scope) next. Both halves of every pair must exist in
    `_LEVELLING_MANIFEST`, so deleting either end fails here rather than leaving
    a dormant exemption behind.
    """
    applies = {(f, w) for f, w, c, _k in _LEVELLING_MANIFEST
               if c in (_APPLY_FUNCS | _EGRESS_FUNCS)}
    builds = {(f, w) for f, w, c, _k in _LEVELLING_MANIFEST
              if c in _BUILD_FUNCS}
    for applier, builder in _CARRIED_BUILDS.items():
        assert applier in applies, (
            f"_CARRIED_BUILDS excuses {applier}, which no longer applies the "
            "correction — delete the entry")
        assert builder in builds, (
            f"_CARRIED_BUILDS points {applier} at {builder}, which does not "
            "build a per-pose correction")


def test_no_node_reimplements_the_transform():
    """No live module may carry a second copy of the sign convention or of the
    old per-node application method.

    Two implementations of a normative transform is how the contract drifts, and
    the composition is not commutative, so a re-derived copy is a *silent* frame
    error rather than a loud one. Both copies that existed before 2026-07-25 are
    named here by their literal text.

    Scope note: this is a cheap belt-and-braces check on the two exact forms that
    were duplicated, not a general "nobody may compose rotations" guard — the AST
    manifests above are the real structural guard. It deliberately does NOT match
    ``teensy_bridge_node._tilt_to_quat``'s ``[-tilt_x, 0, 0]``, which is a
    different transform (the inclinometer reading → ``RobotState.pose_offset_quat``,
    byte-identical to ``can_node``'s) and has nothing to do with the correction.
    """
    offenders = []
    for root, dirs, files in os.walk(_PKG_DIR):
        dirs[:] = [d for d in dirs if d not in ('__pycache__', 'archived')]
        for fname in sorted(files):
            if not fname.endswith('.py'):
                continue
            path = os.path.join(root, fname)
            rel = os.path.relpath(path, _PKG_DIR).replace(os.sep, '/')
            if rel == 'motion/levelling.py':
                continue          # the one implementation
            with open(path, 'r', encoding='utf-8') as fh:
                for lineno, line in enumerate(fh, 1):
                    code = line.split('#')[0]
                    if '-tilt_x, -tilt_y' in code or '_apply_gravity_correction' in code:
                        offenders.append(f"{rel}:{lineno}")
    assert offenders == [], (
        f"a second implementation of the levelling transform: {offenders}")


# ══════════════════════════════════════════════════════════════════
# Behavioural half — drive the surfaces, assert on the PLAN
# ══════════════════════════════════════════════════════════════════


class _CapturePub:
    def __init__(self):
        self.frames = []

    def send(self, msg):
        self.frames.append(msg)

    def close(self):
        pass


def _robot_state(pos_rev=None):
    pos_rev = pos_rev if pos_rev is not None else _ACTIVATE_REV
    rs = RobotState()
    rs.motor_states = [MotorStateSingle(pos_estimate=float(pos_rev[i]))
                       for i in range(6)] + [MotorStateSingle()]
    rs.is_homed = True
    return rs


def _node(mode='TRAJECTORY', offset=_SESSION_OFFSET):
    node = TrajectoryNode(command_pub_factory=_CapturePub, start_emitter=False)
    node._on_robot_state(_robot_state())
    node._on_control_mode(String(data=mode))
    if offset is not None:
        node._on_gravity_offset(Float64MultiArray(data=list(offset)))
    return node


def _expected_rotvec(target_rotvec=(0.0, 0.0, 0.0)):
    R = levelling.correction_from_offset(*_SESSION_OFFSET)
    return levelling.apply_gravity_correction(np.asarray(target_rotvec), R)


def _go_to_pose_req(x=0.0, y=0.0, z=170.0, duration_s=0.0):
    req = GoToPose.Request()
    req.pose = Pose(position=Point(x=x, y=y, z=z), orientation=Quaternion())
    req.duration_s = duration_s
    req.lean_gain = 0.0
    return req


def _timed_req(x=0.0, y=0.0, z=178.0, lead_s=2.5, hold_after=True):
    req = TimedTarget.Request()
    req.pose = Pose(position=Point(x=x, y=y, z=z), orientation=Quaternion())
    req.velocity_mm_s = Vector3()
    req.lead_time_s = lead_s
    req.hold_after = hold_after
    return req


def _platform_pose(x=0.0, y=0.0, z=170.0, publisher='SPACEMOUSE'):
    from geometry_msgs.msg import PoseStamped
    msg = PlatformPoseCommand()
    msg.pose_stamped = PoseStamped()
    msg.pose_stamped.pose = Pose(position=Point(x=x, y=y, z=z),
                                 orientation=Quaternion())
    msg.publisher = publisher
    return msg


def _plan_end_rotvec(node):
    plan = node._active_plan
    return np.asarray(plan.state_at(plan.total_duration)[0])[3:6]


def _corrected_catch_target(node, x=0.0, y=0.0, z=170.0, tilt=None):
    """Test-local reconstruction of the deleted ``_catch_target_from_msg``
    (R4, 2026-09-24 — the FSM deletion retired ``_on_dynamic_target`` /
    ``_catch_target_from_msg`` / ``_svc_arm_catch`` along with the rest of the
    catch-reach node plumbing; ``planner.build_catch`` has no live production
    caller left and is KEPT as this contract's direct test vehicle, see
    ``motion/skills/INVARIANTS.md`` row I-PLAN-7).

    Returns ``(corrected_catch_pose, uncorrected_receive_tilt)`` — the same two
    quantities the deleted method handed to ``build_catch``: the CORRECTED pose
    (C-LEVEL-1 E2 — where the legs are commanded) and the RAW wire tilt
    (C-CATCH-1 — what the ball is physically doing, deliberately uncorrected).
    ``tilt`` is the gravity-referenced receive tilt on the (former) wire
    message; ``None`` means an identity orientation, matching
    ``_dynamic_target``'s old default.
    """
    seat = np.zeros(2) if tilt is None else np.asarray(tilt, dtype=float)
    raw = np.array([x, y, z, seat[0], seat[1], 0.0])
    correction = levelling.correction_for_pose(
        node._gravity_offset, node._active_tilt_map(), raw)
    target = levelling.correct_pose(raw, correction)
    return target, seat


# ── E rows: the correction reaches the installed PLAN ────────────


def test_E3_go_to_pose_identity_lands_corrected_in_the_plan():
    node = _node()
    assert node._svc_go_to_pose(_go_to_pose_req(z=175.0, duration_s=2.0),
                                GoToPose.Response()).accepted is True
    assert np.allclose(_plan_end_rotvec(node), _expected_rotvec(), atol=1e-12)


def test_E4_timed_target_identity_lands_corrected_in_the_plan():
    node = _node()
    assert node._svc_timed_target(_timed_req(z=178.0),
                                  TimedTarget.Response()).accepted is True
    plan = node._active_plan
    # The reach segment's endpoint is the target; hold_after=True keeps it there.
    assert np.allclose(_plan_end_rotvec(node), _expected_rotvec(), atol=1e-12)
    assert plan.total_duration > 0.0


def test_E5_go_home_targets_the_corrected_neutral():
    node = _node()
    resp = node._svc_go_home(Trigger.Request(), Trigger.Response())
    assert resp.success is True
    end = np.asarray(node._active_plan.final_pose)
    assert np.allclose(end[:3], node._neutral_pose[:3], atol=1e-12)
    assert np.allclose(end[3:6], _expected_rotvec(), atol=1e-12)
    # ...and the stored constant is NOT mutated (correct at use, not at
    # construction — a corrected stored constant double-applies on the next offset)
    assert np.allclose(node._neutral_pose, [0.0, 0.0, hw.JB_OP_DEFAULT_ACTIVE_Z_MM,
                                            0.0, 0.0, 0.0], atol=1e-15)


def test_E6_timed_target_hold_after_false_returns_to_the_corrected_neutral():
    """The path Phase 0 found. It has no production client, which is exactly why
    only a structural guard could have caught it."""
    node = _node()
    assert node._svc_timed_target(_timed_req(x=12.0, z=185.0, lead_s=3.0,
                                             hold_after=False),
                                  TimedTarget.Response()).accepted is True
    end = np.asarray(node._active_plan.final_pose)
    assert np.allclose(end[:3], node._neutral_pose[:3], atol=1e-2)
    assert np.allclose(end[3:6], _expected_rotvec(), atol=1e-9)


def test_E1_platform_pose_target_is_corrected():
    node = _node(mode='SPACEMOUSE')
    node._on_platform_pose(_platform_pose(z=170.0))
    target, _stamp = node._follower_target
    assert np.allclose(target[3:6], _expected_rotvec(), atol=1e-12)
    assert np.allclose(target[:3], [0.0, 0.0, 170.0], atol=1e-12)


def test_E2_catch_target_is_corrected_in_the_plan():
    """Ported at R4 (2026-09-24): the deleted `_on_dynamic_target` used to
    install this through `_svc_arm_catch` + `_plan_and_install_catch`. Both are
    gone, so this drives the same claim onto `planner.build_catch` directly —
    the retained C-LEVEL-1 test vehicle (see `_corrected_catch_target`)."""
    from jugglebot.motion.trajectory import planner as _planner
    node = _node()
    target, seat = _corrected_catch_target(node, z=172.0)
    state0 = (np.asarray(node._current_state()[0], dtype=float),
             np.zeros(6), np.zeros(6))
    plan, _report = _planner.build_catch(
        state0, target, 1.2, node._limits, node._geom,
        settle_hold_s=node._catch_settle_hold_s, receive_tilt=seat)
    reach_end = np.asarray(plan.state_at(plan.segments[0].duration)[0])
    assert np.allclose(reach_end[3:6], _expected_rotvec(), atol=1e-9)


# ── D rows: derived poses are NEVER corrected (the mirror bug) ───


def test_D1_fk_seed_is_not_corrected():
    """C-LEVEL-1's second half, made executable.

    Seed from leg lengths that correspond to an ALREADY-corrected hold; the
    seeded plan's rotvec must equal the FK rotvec exactly. Routing the seed
    through the correction would read −1.5576° where the platform sits at
    −0.7788°.
    """
    node = _node()
    # Legs physically parked at the corrected neutral.
    R = levelling.correction_from_offset(*_SESSION_OFFSET)
    corrected = levelling.correct_pose(node._neutral_pose, R)
    from jugglebot.motion.ik_solver import pose_to_leg_lengths, rotvec_to_rot_matrix
    lengths = pose_to_leg_lengths(corrected[:3],
                                  rotvec_to_rot_matrix(corrected[3:6]), node._geom)
    pos_rev = np.asarray(lengths, dtype=float) * np.asarray(node._geom.mm_to_rev)

    node._on_robot_state(_robot_state(pos_rev=pos_rev))
    assert node._seed_hold_from(pos_rev) is True

    ext_mm = pos_rev / np.asarray(node._geom.mm_to_rev)
    fk_pos, fk_rot, _J = leg_lengths_to_pose(ext_mm, node._geom)
    fk_rotvec = rot_matrix_to_rotvec(fk_rot)
    seeded = np.asarray(node._active_plan.state_at(0.0)[0])
    assert np.allclose(seeded[3:6], fk_rotvec, atol=1e-12), \
        "an FK seed was re-corrected — the mirror bug"
    # And it is NOT the double-corrected value.
    doubled = levelling.apply_gravity_correction(fk_rotvec, R)
    assert not np.allclose(seeded[3:6], doubled, atol=1e-6)


def test_D2_hold_service_is_not_corrected():
    node = _node()
    before = np.asarray(node._current_state()[0])[3:6].copy()
    assert node._svc_hold(Trigger.Request(), Trigger.Response()).success is True
    assert np.allclose(np.asarray(node._active_plan.final_pose)[3:6], before,
                       atol=1e-12)


def test_D3_reseed_from_measured_is_not_corrected():
    node = _node()
    measured = node._measured_pose()
    assert measured is not None
    assert node._svc_reseed_from_measured(
        Trigger.Request(), Trigger.Response()).success is True
    assert np.allclose(np.asarray(node._active_plan.final_pose)[3:6],
                       measured[3:6], atol=1e-9)


# ── Application counting, per E/D ROW (not per surface) ──────────


class _CountingCorrect:
    """Wrap `levelling.correct_pose` and count applications."""

    def __init__(self, real):
        self._real = real
        self.count = 0

    def __call__(self, pose, correction):
        self.count += 1
        return self._real(pose, correction)


@pytest.fixture
def counted(monkeypatch):
    counter = _CountingCorrect(levelling.correct_pose)
    monkeypatch.setattr(levelling, 'correct_pose', counter)
    return counter


@pytest.mark.parametrize('surface,rows', [
    ('go_to_pose', 1),          # E3
    ('timed_target_hold', 1),   # E4
    ('timed_target_return', 2),  # E4 + E6 — ONE surface, TWO external poses
    ('go_home', 1),             # E5
    ('platform_pose', 1),       # E1
    # 'dynamic_target' (E2) was REMOVED at R4 (2026-09-24): `_on_dynamic_target`
    # / `_svc_arm_catch` no longer exist, so this per-SURFACE "exactly N applies"
    # model has no live row to drive it onto any more — E2's replacement, the
    # skill stack's CATCH segment, does not fit this model at all: its
    # `receive_tilt` pin is corrected by `unified_cycle._tilts_to_plan`, which
    # calls `levelling.correct_pose` ONCE PER KNOT of the cycle's tilt series,
    # not once per external pose, so a fixed `rows` count here would be
    # meaningless. The still-live claim this row protected — one correction
    # LOOKUP per window, built at the seed and carried through it (E8 /
    # I-LEVEL-2) — is driven by `tests/ros/test_unified_cycle_levelling.py`
    # and `tests/motion/test_skills_executor.py::
    # test_the_spliced_meta_keeps_the_HEADS_levelling_frame`, not here.
])
def test_external_surface_applies_the_correction_exactly_once_per_row(
        surface, rows, counted):
    """A final-rotvec equality check cannot distinguish "corrected once" from
    "corrected, re-corrected, and accidentally un-corrected". A count can.

    "Exactly one per surface" is unimplementable here for the same reason the
    manifest key had to widen: `timed_target(hold_after=False)` is one surface
    carrying two independent external poses.
    """
    node = _node(mode='SPACEMOUSE' if surface == 'platform_pose' else 'TRAJECTORY')
    counted.count = 0                       # ignore construction-time calls
    if surface == 'go_to_pose':
        assert node._svc_go_to_pose(_go_to_pose_req(z=175.0, duration_s=2.0),
                                    GoToPose.Response()).accepted is True
    elif surface == 'timed_target_hold':
        assert node._svc_timed_target(_timed_req(),
                                      TimedTarget.Response()).accepted is True
    elif surface == 'timed_target_return':
        assert node._svc_timed_target(
            _timed_req(x=12.0, z=185.0, lead_s=3.0, hold_after=False),
            TimedTarget.Response()).accepted is True
    elif surface == 'go_home':
        assert node._svc_go_home(Trigger.Request(),
                                 Trigger.Response()).success is True
    elif surface == 'platform_pose':
        node._on_platform_pose(_platform_pose())
    assert counted.count == rows


@pytest.mark.parametrize('surface', ['hold', 'reseed_from_measured', 'seed',
                                     'graceful_stop'])
def test_derived_surface_applies_the_correction_exactly_zero_times(
        surface, counted):
    """'arm_catch' was REMOVED at R4 (2026-09-24): `_svc_arm_catch` no longer
    exists — the arm/disarm catch latch was deleted with the rest of the FSM
    catch-reach plumbing, so there is no surviving surface to assert 'applies
    nothing' about."""
    node = _node()
    counted.count = 0
    if surface == 'hold':
        node._svc_hold(Trigger.Request(), Trigger.Response())
    elif surface == 'reseed_from_measured':
        node._svc_reseed_from_measured(Trigger.Request(), Trigger.Response())
    elif surface == 'seed':
        node._seed_hold_from(_ACTIVATE_REV)
    elif surface == 'graceful_stop':
        node._install_graceful_stop('test')
    assert counted.count == 0


# ── The regression this whole plan exists to fix ────────────────


def _positioned_then_catch(node, tilt=None):
    """`go_to_pose(identity)` → run it out → a `build_catch` reach at the same
    xyz, fed the CORRECTED target the deleted `_catch_target_from_msg` used to
    build (see `_corrected_catch_target`). Returns (held rotvec before the
    catch, the built catch plan). `planner.build_catch` is called DIRECTLY —
    ported at R4 (2026-09-24): the node no longer has a
    `catch/dynamic_target` ingest to drive this through."""
    from jugglebot.motion.trajectory import planner as _planner
    assert node._svc_go_to_pose(_go_to_pose_req(z=170.0, duration_s=1.0),
                                GoToPose.Response()).accepted is True
    node._plan_t0 = node._plan_t0 - (node._active_plan.total_duration + 0.05)
    held = np.asarray(node._current_state()[0])[3:6].copy()
    target, seat = _corrected_catch_target(node, x=0.0, y=0.0, z=170.0,
                                           tilt=tilt)
    state0 = (np.asarray(node._current_state()[0], dtype=float),
             np.zeros(6), np.zeros(6))
    plan, _report = _planner.build_catch(
        state0, target, 1.2, node._limits, node._geom,
        settle_hold_s=node._catch_settle_hold_s, receive_tilt=seat)
    return held, plan


def test_positioning_and_catch_land_in_the_same_frame():
    """The 2026-07-25 anomaly, as an executable regression.

    Before the fix, `go_to_pose(identity)` parked the platform at plan-frame
    `rx = 0` while `catch/dynamic_target(identity)` asked for plan-frame
    `rx = −0.7788°`, so `build_catch` planned a min-jerk **reach between two
    frames** — the tilt the operator saw before every toss. After the fix the
    reach's NET tilt displacement is exactly zero: the two surfaces agree.

    The assertion is on the reach segment's net displacement rather than on a
    flat rx trace, because `build_catch` deliberately ramps a tilt-through-seat
    residual whenever the commanded tilt is non-zero — a *separate* effect that
    this contract does not close (see
    ``test_catch_through_seat_aims_off_the_gravity_referenced_receive_tilt``). Net reach
    displacement isolates the frame question exactly, and it is the quantity that
    was −0.7788° on the day.
    """
    node = _node()
    held, plan = _positioned_then_catch(node)
    reach_end = np.asarray(plan.state_at(plan.segments[0].duration)[0])[3:6]
    assert np.allclose(reach_end, held, atol=1e-12), (
        "the catch reach commanded a net tilt displacement of "
        f"{np.degrees(np.linalg.norm(reach_end - held)):.4f}° from the pose the "
        "positioning move parked at — the positioning and catch surfaces are in "
        "different frames, which is the 2026-07-25 anomaly")


def test_the_frame_regression_would_fire_without_the_fix():
    """Prove the assertion above is not vacuous.

    Reproduces the PRE-fix geometry directly through the planner: an uncorrected
    positioning park (`rx = 0`, what `go_to_pose` produced before Phase 2) with
    the corrected catch target. The reach's net tilt displacement is then the
    full correction — exactly what the previous test forbids.
    """
    from jugglebot.motion.trajectory import planner as _planner
    node = _node()
    R = levelling.correction_from_offset(*_SESSION_OFFSET)
    uncorrected_park = np.asarray(node._neutral_pose, dtype=float)
    catch_target = levelling.correct_pose(uncorrected_park, R)

    plan, _report = _planner.build_catch(
        (uncorrected_park, np.zeros(6), np.zeros(6)), catch_target, 1.2,
        node._limits, node._geom,
        settle_hold_s=node._catch_settle_hold_s, hold_after=True)
    reach_end = np.asarray(plan.state_at(plan.segments[0].duration)[0])[3:6]
    net = float(np.linalg.norm(reach_end - uncorrected_park[3:6]))
    assert net == pytest.approx(0.01364585, rel=1e-6), (
        "the pre-fix geometry must show the full correction as a net reach "
        "displacement, or the regression test above proves nothing")


def test_the_reach_excursion_across_the_plan_is_gone_after_c_catch_1(monkeypatch):
    """Sample ACROSS the reach, not only at its endpoints.

    The plan requires an across-plan sample twice over ("the 2026-07-25 signature
    was a mid-plan excursion to +2.32°, so an endpoint-only assertion would have
    passed while the platform tilted"). The net-displacement assertion above is
    endpoint-only by construction, so this is its across-plan half.

    **Re-pointed 2026-07-26 when C-CATCH-1 landed**
    (`ros_ws/docs/catch_arrival_contract.md`). Under C-LEVEL-1 alone this test
    pinned a swing it could not remove: `build_catch` read `catch_pose[3:5]` as the
    receive tilt, so a gravity-LEVEL catch under a correction still got a non-zero
    arrival twist and the reach swung `(16/81)·rate·|tdir_x|` = 0.789132 °/s of
    lead — +0.94696° above the park at this fixture's ~1.2 s lead, and +2.92° at
    the 3.71 s lead the reference session ran. C-CATCH-1 passes the
    gravity-referenced receive tilt separately; a level catch's is the zero vector,
    so the arrival twist is zero and the reach is FLAT — `p0 == p1` with no twist
    term left to bulge it.

    The pre-fix closed form is kept below and asserted against the pre-fix
    geometry, because a test that only says "flat now" cannot tell a fixed
    amplifier from a deleted feature.

    **Three blocks, and the middle one is why the segment count still discriminates
    the FRAME.** The manufactured seat rate shipped to 0.0 on 2026-07-26, and
    `build_catch` gates its whole seat block on `rate > 0.0` — so at the shipped
    default a third segment cannot appear for ANY frame, correct or reverted, and a
    `len(segments) == 2` assertion carrying the diagnosis "the through-seat
    re-engaged off a frame that is not the gravity frame" points at an unreachable
    state. Block 1 keeps the shipped-default pin with its message narrowed to what
    is provable there; block 2 re-runs the identical fixture with the rate restored,
    where a reverted frame WOULD hand `build_catch` a non-zero receive tilt and
    produce exactly that third segment. Both blocks assert flatness, because the
    across-plan flatness is what the frame fix buys and it holds at either rate
    (a gravity-level catch's wire receive tilt is the zero vector, so `smag == 0`
    and the seat never engages however fast it is allowed to turn).
    """
    from jugglebot.motion.trajectory import planner as _planner
    node = _node()
    held, plan = _positioned_then_catch(node)
    reach = plan.segments[0]
    ts = np.linspace(0.0, reach.duration, 24001)
    rx = np.degrees(np.array(
        [np.asarray(plan.state_at(float(t))[0])[3] for t in ts]))
    ry = np.degrees(np.array(
        [np.asarray(plan.state_at(float(t))[0])[4] for t in ts]))
    held_rx = float(np.degrees(held[0]))
    held_ry = float(np.degrees(held[1]))

    # Flat across the WHOLE reach, on both tilt axes — not merely equal at the
    # endpoints. The plan carries no through-seat decay segment at all.
    assert float(np.ptp(rx)) == pytest.approx(0.0, abs=1e-12)
    assert float(np.ptp(ry)) == pytest.approx(0.0, abs=1e-12)
    assert float(np.max(np.abs(rx - held_rx))) == pytest.approx(0.0, abs=1e-12)
    assert float(np.max(np.abs(ry - held_ry))) == pytest.approx(0.0, abs=1e-12)
    assert len(plan.segments) == 2, (
        'a level catch must be reach + quiescent hold; a third segment at the '
        'SHIPPED 0.0 rate means a seat was manufactured or requested where the '
        'builder is supposed to manufacture nothing')

    # ── block 2: the same fixture where the FRAME is observable ────────────────
    # With a manufactured rate restored, a `receive_tilt` that carried the levelling
    # correction (the pre-C-CATCH-1 aim) would be non-zero and the seat WOULD engage.
    # It is the zero vector because the wire orientation is gravity-referenced, so the
    # reach stays flat and two-segment — and now that says something about the frame.
    _set_seat_rate(monkeypatch)
    seated_node = _node()
    seated_held, seated_plan = _positioned_then_catch(seated_node)
    seated_reach = seated_plan.segments[0]
    seated_ts = np.linspace(0.0, seated_reach.duration, 24001)
    seated_rx = np.degrees(np.array(
        [np.asarray(seated_plan.state_at(float(t))[0])[3] for t in seated_ts]))
    seated_ry = np.degrees(np.array(
        [np.asarray(seated_plan.state_at(float(t))[0])[4] for t in seated_ts]))
    assert float(np.ptp(seated_rx)) == pytest.approx(0.0, abs=1e-12)
    assert float(np.ptp(seated_ry)) == pytest.approx(0.0, abs=1e-12)
    assert float(np.max(np.abs(seated_rx - float(np.degrees(seated_held[0]))))) \
        == pytest.approx(0.0, abs=1e-12)
    assert len(seated_plan.segments) == 2, (
        'a third segment means the through-seat re-engaged off a frame that is not '
        'the gravity frame — the receive tilt reaching build_catch is carrying the '
        'levelling correction instead of the wire orientation')

    # The pre-fix geometry, at the identical lead, through the identical planner —
    # aim the seat at the PLAN-FRAME tilt (what `build_catch` used to read) and
    # request the rate explicitly (what it used to manufacture).
    pre_plan, _rep = _planner.build_catch(
        (np.asarray(node._current_state()[0], dtype=float),
         np.zeros(6), np.zeros(6)),
        np.asarray(plan.segments[0].p1, dtype=float), reach.duration,
        node._limits, node._geom, settle_hold_s=node._catch_settle_hold_s,
        receive_tilt=held[:2],
        tilt_through_rate_radps=_PRE_FIX_SEAT_RATE_RADPS)
    pre_rx = np.degrees(np.array(
        [np.asarray(pre_plan.state_at(float(t))[0])[3] for t in ts]))
    tdir_x = abs(held[0]) / float(np.hypot(held[0], held[1]))
    slope_deg_per_s = np.degrees((16.0 / 81.0)
                                 * _PRE_FIX_SEAT_RATE_RADPS
                                 * tdir_x)
    assert slope_deg_per_s == pytest.approx(0.789132, abs=1e-6)
    assert (float(np.max(pre_rx)) - held_rx) / reach.duration == pytest.approx(
        slope_deg_per_s, rel=1e-4)
    # ...and it peaked at s = 2/3 of the reach, the closed-form phi extremum.
    assert float(ts[int(np.argmax(pre_rx))] / reach.duration) == pytest.approx(
        2.0 / 3.0, abs=1e-3)
    # The whole swing is what C-CATCH-1 removed.
    assert float(np.max(pre_rx)) - held_rx > 0.9


def test_catch_through_seat_aims_off_the_gravity_referenced_receive_tilt(
        monkeypatch):
    """The defect this contract SURFACED, now closed by C-CATCH-1.

    `build_catch` used to read ``catch_pose[3:5]`` as "the receive tilt" and ramp a
    tilt-through-seat residual along it (`_CATCH_TILT_THROUGH_RATE_RADPS`, decayed
    over `tilt_decay_s`, overshooting by `_CATCH_TILT_OVERSHOOT_FRAC·rate·decay`).
    That premise holds only while the commanded frame IS the gravity frame. With a
    levelling correction loaded, a *gravity-level* catch (identity receive tilt on
    the wire) arrived as a non-zero plan-frame tilt — the correction itself — so
    the through-seat engaged and ramped the platform **0.3008° off gravity-level
    exactly at ball contact**, in the correction's own direction. On the 2026-07-25
    bag that is the recorded settle:

      * closed form settle = −1.078408° rx, −0.095775° ry
      * bag observed       = −1.0784° rx, −0.0958° ry (flat, release −0.5 s → +2 s)
      * residual vs gravity 0.3008° ⇒ 16.5 mm drift at 3.93 m/s over 0.8 s,
        against the 16 mm tracker-measured catch error

    `ros_ws/docs/catch_arrival_contract.md` (C-CATCH-1) passes the
    gravity-referenced receive tilt to `build_catch` as its own argument, so the
    seat aims at what the BALL is doing. This test now pins both halves: a level
    catch settles exactly ON its target (residual 0.0000°, the 16.5 mm gone), and
    a genuinely tilted receive tilt still gets a through-seat — the amplifier was
    fixed, not the feature deleted.

    The un-levelled 2026-07-25 15:04 baseline was flat for the same reason in
    reverse: with no correction, a level catch target has `tmag == 0`, which
    disabled the through-seat entirely. C-CATCH-1 makes every session behave that
    way, correction or not.

    **Half (b) runs with the manufactured seat rate RESTORED to its pre-2026-07-26
    value.** The shipped default is now 0.0 (the builder manufactures no motion), so
    at the default half (b) would find two segments and no seat to check the aim of
    — and the AIM is what this test is for. What it asserts is a property of the
    seat *whenever there is one*: it points where the BALL is, not where the
    levelling correction is. Patching the module constant is the only way to reach
    it through the node's own `_plan_and_install_catch`, which (correctly) never
    passes `tilt_through_rate_radps`.
    """
    from jugglebot.motion.trajectory import planner as _planner
    node = _node()
    held, plan = _positioned_then_catch(node)

    # (a) A gravity-level catch settles ON gravity-level, with no seat at all.
    final = np.asarray(plan.final_pose)[3:5]
    assert np.allclose(final, held[:2], atol=1e-15)
    assert np.degrees(np.linalg.norm(final - held[:2])) == pytest.approx(
        0.0, abs=1e-12), 'the settle must no longer sit 0.3008° off gravity-level'
    assert len(plan.segments) == 2

    # The PRE-fix settle, from the same planner with the old (plan-frame) aim and
    # the rate requested explicitly — so the number that fell out of the bag stays
    # reproducible and this test cannot pass by the seat having been removed.
    tdir = held[:2] / float(np.hypot(held[0], held[1]))
    overshoot = (_planner._CATCH_TILT_OVERSHOOT_FRAC
                 * _PRE_FIX_SEAT_RATE_RADPS * 0.15)
    pre_plan, _rep = _planner.build_catch(
        (np.asarray(node._current_state()[0], dtype=float),
         np.zeros(6), np.zeros(6)),
        np.asarray(plan.segments[0].p1, dtype=float), 1.2,
        node._limits, node._geom, settle_hold_s=node._catch_settle_hold_s,
        receive_tilt=held[:2],
        tilt_through_rate_radps=_PRE_FIX_SEAT_RATE_RADPS)
    pre_final = np.asarray(pre_plan.final_pose)[3:5]
    assert np.allclose(pre_final, held[:2] + overshoot * tdir, atol=1e-12)
    assert np.degrees(pre_final[0]) == pytest.approx(-1.078408, abs=1e-6)
    assert np.degrees(pre_final[1]) == pytest.approx(-0.095775, abs=1e-6)
    assert np.degrees(np.linalg.norm(pre_final - held[:2])) == pytest.approx(
        0.300803, abs=1e-5)

    # (b) A REAL receive tilt still gets a through-seat, aimed along the WIRE
    # tilt and not along the wire tilt composed with the correction — with the
    # manufactured rate restored (see the docstring; at the shipped 0.0 there is no
    # seat on any catch and the aim is unobservable).
    _set_seat_rate(monkeypatch)
    wire_tilt = np.array([0.03, -0.12])          # 1.72° / −6.88°, gravity frame
    node2 = _node()
    _held2, tilted = _positioned_then_catch(node2, tilt=wire_tilt)
    assert len(tilted.segments) == 3, 'a real receive tilt must still be seated'
    reach_end = np.asarray(tilted.state_at(tilted.segments[0].duration)[0])[3:5]
    seat = np.asarray(tilted.final_pose)[3:5] - reach_end
    wire_dir = wire_tilt / float(np.linalg.norm(wire_tilt))
    assert np.allclose(seat / float(np.linalg.norm(seat)), wire_dir, atol=1e-9), (
        'the through-seat must run along the GRAVITY-REFERENCED receive tilt')
    assert float(np.linalg.norm(seat)) == pytest.approx(overshoot, abs=1e-12)
    # ...and the plan-frame tilt it would have aimed at instead is a measurably
    # different direction, so (b) is not vacuous.
    plan_frame_dir = reach_end / float(np.linalg.norm(reach_end))
    assert float(np.degrees(np.arccos(
        float(np.clip(np.dot(plan_frame_dir, wire_dir), -1.0, 1.0))))) > 1.0


def test_without_a_correction_nothing_changes():
    """Identity correction ⇒ every surface behaves exactly as before Phase 2.

    This is what makes the migration safe to land un-levelled, and it is why the
    pre-existing `timed_target(hold_after=False)` neutral-return test stays green.
    """
    node = _node(offset=None)
    assert node._svc_go_home(Trigger.Request(), Trigger.Response()).success is True
    assert np.allclose(np.asarray(node._active_plan.final_pose),
                       node._neutral_pose, atol=1e-12)


def test_in_flight_plan_keeps_its_frame_when_a_new_offset_arrives():
    """C-LEVEL-1's in-flight rule.

    An emitter-side correction would instead step `u0` by the full offset delta
    on the very next 25 ms knot — 2.77 mm / 0.039 rev for this offset, an
    instantaneous ~111 mm/s leg transient that the pump's 0.3 rev step gate would
    NOT catch. Ingest-side placement gives this rule for free: the correction is
    baked into the plan's endpoint at build time and nothing re-reads it.
    """
    node = _node()
    assert node._svc_go_to_pose(_go_to_pose_req(z=175.0, duration_s=2.0),
                                GoToPose.Response()).accepted is True
    end_before = np.asarray(node._active_plan.final_pose).copy()

    node._on_gravity_offset(Float64MultiArray(data=[0.05, -0.03]))
    assert np.array_equal(np.asarray(node._active_plan.final_pose), end_before), \
        "a live plan was re-framed by a new gravity offset"

    # The NEXT install picks the new correction up.
    node._plan_t0 = node._plan_t0 - (node._active_plan.total_duration + 0.05)
    assert node._svc_go_home(Trigger.Request(), Trigger.Response()).success is True
    R_new = levelling.correction_from_offset(0.05, -0.03)
    assert np.allclose(np.asarray(node._active_plan.final_pose)[3:6],
                       levelling.apply_gravity_correction(np.zeros(3), R_new),
                       atol=1e-12)


# `test_correction_never_moves_the_catch_reach_envelope` was DELETED at R4
# (2026-09-24), not ported. Its claim was about the catch-reach-envelope latch
# (`_catch_envelope_center`, set by the deleted `_svc_arm_catch`) staying
# position-only under a tilt correction. That mechanism is not merely moved —
# it is RETIRED outright: `_catch_envelope_center` is now written only to
# `None` (its one remaining writer, `_on_control_mode`'s reset), no method
# still sets it to a real centre, and `motion/trajectory/catch_reach.py` (the
# module that used to own the envelope check) was deleted the same day with
# its needed body ported to `tools/probes/displaced_reach_frontier.py` as a
# measurement, not a command (see `motion/skills/INVARIANTS.md` rows C-REACH-1
# / I-CATCH-1, both RETIRE@R4). There is no live enforcement point left to
# re-drive this claim onto; `levelling.correct_pose`'s own docstring still
# states the general position-untouched fact this test used to exercise.


def test_the_receive_tilt_leaves_the_ingest_UNCORRECTED():
    """C-LEVEL-1 and C-CATCH-1 pull the same wire message two different ways.

    Ported at R4 (2026-09-24): `catch/dynamic_target` / `_catch_target_from_msg`
    are gone, so this is driven through `_corrected_catch_target` — the
    test-local port of what that method used to hand over: the **corrected**
    pose (where the legs are commanded — C-LEVEL-1 E2) and the **uncorrected**
    receive tilt (what the ball is physically doing — C-CATCH-1's seat
    direction). Correcting the second is a one-token slip that restores the
    2026-07-25 defect in full, and it is invisible to every other test in this
    file: the corrected pose would still be right.
    """
    node = _node()
    wire = np.array([0.03, -0.12])                # gravity-referenced receive tilt
    target, seat = _corrected_catch_target(node, z=172.0, tilt=wire)

    assert np.allclose(seat, wire, atol=1e-12), (
        'the receive tilt must be the WIRE orientation, uncorrected')
    R = levelling.correction_from_offset(*_SESSION_OFFSET)
    assert np.allclose(target[3:6],
                       levelling.apply_gravity_correction(
                           np.array([wire[0], wire[1], 0.0]), R), atol=1e-12)
    # ...and the two genuinely differ, or the assertion above proves nothing.
    assert float(np.degrees(np.linalg.norm(target[3:5] - seat))) > 0.5

    # With no correction loaded they coincide, which is why `sim/` (no levelling
    # concept at all) is correct to let `build_catch` fall back to the catch pose.
    node_off = _node(offset=None)
    target_off, seat_off = _corrected_catch_target(node_off, z=172.0, tilt=wire)
    assert np.allclose(target_off[3:5], seat_off, atol=1e-12)
