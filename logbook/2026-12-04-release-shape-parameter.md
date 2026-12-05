---
title: "C-HAND-5 release shape is an operator parameter (trajectory_node release_acc_step, default the step), latched per segment, refused mid-goal and never mixed across a splice, for the step against continuous A/B (FEAT-77)"
type: feature
date: 2026-12-04
status: complete
phase: "FEAT-77 (release shape A/B)"
subsystem: motion
related_entries:
  - 2026-11-02-hand-release-step.md
  - 2026-11-02-hand-top-margin-and-70a.md
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/skills/segments.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/executor.py
  - ros_ws/src/jugglebot/jugglebot/trajectory_node.py
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - ros_ws/src/jugglebot/launch/jugglebot_launch.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - tests/motion/test_release_step.py
  - tests/ros/test_trajectory_node.py
---

# The release shape becomes an operator parameter

**What.** `SegmentConfig.release_acc_step` (`None` means `unified_cycle.RELEASE_ACC_STEP`, read at plan time) selects the Hand's release shape for every window of a segment. `segments._cup_cfg` builds one `CupCycleConfig` per segment and passes it to all six `uc.plan_*` calls. `trajectory_node` declares `release_acc_step` (default `True`, the step) and accepts it as a launch argument (`release_acc_step:=false`) or live (`ros2 param set /trajectory_node release_acc_step false`). **Why:** FEAT-77 flies a step against continuous A/B, and the operator has to switch shapes without editing code. With the default, plans are unchanged to the float.

**Readers before the change (grep `RELEASE_ACC_STEP|release_acc_step`, code only).** `unified_cycle.py` 5 (the constant, `build_cup_config`, `post_release_cup_config`, `_meta_for`), `cup_cycle.py` 5 (field, default, release rows, `release_seated`), probes `release_step_shape.py` 3 and `hand_stall_stop.py` 1, and tests 12 in 6 files. All production reads go through `build_cup_config`. Its only production caller was `plan_cycle`'s `None` default, and the skill stack never passed a `cup_cfg`. Now `segments._cup_cfg` passes it explicitly. Three callers keep the module default:
- the node's legacy SETTLE (no release);
- `bump.py` (`z_max_m` only, which does not depend on the shape);
- skill_node's offline nomination.

The online check runs in `trajectory_node` with the live config.

## Safety walk-through (written before the code)

1. **One shape for a release's rows and the brake tail after it.** A THROW segment is a LAUNCH window (release rows) joined to a SETTLE window seeded from the release mark (`release_state_from_meta`). Both are planned in the same `plan_segment` call with one `cfg`, so they cannot differ. The risk is a splice. A later segment seeded inside this segment's post-release tail inherits the seed from the mark (`release_state_at_knot`), but its C-HAND-6 top margin comes from its own config (`post_release_cup_config`). Consider a stepped seed planned with a continuous config. It loses the margin, and the Hand brakes towards the unlowered top. That is the BUG-57 top-stop hazard. Two fences prevent it:
   - **Node:** `_apply_release_acc_step_param` refuses a change while a solve is in flight or a plan streams. This is `_hold_change_blocker`, the hold's own fence.
   - **Executor:** this is the invariant's single enforcement point, `executor.release_shape_splice_refusal`. It refuses `RELEASE_SHAPE_MIXED` when a splice would plan at one shape into a live record that holds a release of the other shape (`ReleaseMark.brake_accel_mm_s2` set means stepped). The check runs in `check_segment` and `install_segment` alike, and it closes the gap the node fence leaves, where a change lands between a solve's return and its install.

   A fresh origin plans from rest and mixes nothing. skill_node treats the code as not evaluated (`_CHECK_NOT_EVALUATED_CODES`), so it does not blame the command.
2. **Feasibility gate.** The C-HAND-5 exemption (`HAND_LIMIT_C2` at `CyclePlan.release_step_knots`) and the seam declaration come from the mark (`_seam_is_release_step`), not from the config. A continuous plan declares no step knot and its mark carries no brake seed. Test: `test_the_continuous_field_reproduces_the_pre_step_release`. C-HAND-6 is switched off for the continuous shape by design (`post_release_cup_config`), which reproduces the pre-2026-11-02 box.
3. **Peaks.** Ran `/tmp/claude-1000/s/804416119373/scratchpad/peaks.py` (the `release_step_shape.plan_pair` harness at `nominate.default_limits()`: Hand 4500 rev/s^2, 200 rev/s; Leg 5200 mm/s^2, 200000 mm/s^3) on 2026-12-04, in level and pose mode, with identical results. In the table, accel is in rev/s^2, velocity in rev/s, and the top of stroke in rev:

   | shape | Apex | THROW acc | STEADY acc | vel | top (max 10.45) |
   |---|---|---|---|---|---|
   | step | 0.95 | 2484 | 2507 | 132.5 | 9.353 |
   | continuous | 0.95 | 2866 | 3099 | 132.9 | 10.172 / 10.190 |
   | step | 1.05 | 2809 | 2809 | 139.3 | 9.308 |
   | continuous | 1.05 | 3270 | 3484 | 139.7 | 10.209 |

   Every case passes the gate and a fresh `validate_cycle`, and the throw envelope accepts every case. The harness's self-throw is vertical at a fixed Site, so the Platform does not move (Leg peaks 0). Continuous brakes 0.26-0.28 rev under the catch prime. This is the pre-step shape, but the Hand motor was overheated on 2026-11-20, so FEAT-77's abort list names the top of stroke.

**Verification.** (2026-12-04, `pytest -q tests/motion/test_release_step.py tests/motion/test_skills_segments.py tests/motion/test_pose_planner.py tests/ros/test_trajectory_node.py`): 257 passed. Gate: see the commit message.

**Audit residual.** With the continuous shape the C-HAND-6 top margin is off, so the only backstops are the firmware clip (10.50 rev) and MAX_DEVIATION; FEAT-77 guards the Sitting with its abort criterion (peak `pos_meas` above 10.40 rev, or Hand current saturated at the top, after the first continuous block). A code-side margin for the continuous shape is an open owner decision. The refusal's DEBUG line now carries `release_acc_step=<bool>` (log only: skill_node parses the returned message), and the launch argument compares case-insensitively.

**Gate history (honest).** (2026-12-04, `flock /tmp/jugglebot-tests.lock ./run_tests.sh -q`, an earlier run before the audit fixes): FAIL with one failure, `test_no_avoid_words_in_live_docs` (wording in the FEAT-77 map Item, since fixed). (2026-12-04, same command, first run after the audit fixes): FAIL with one failure, `tests/sim/test_map_items.py::test_item_bodies_are_readable` (the Item's `do:` block was 1170 characters against the 500 cap; restructured as a nested list). (2026-12-04, same command, after that fix): **PASS** (`Summary [gate]: parallel 881s (rc=0) | serial 35s (rc=0) | total 916s`, `RESULT: PASS`).

**2026-12-05: nomination gap closed.** The third module-default caller above, skill_node's offline nomination (and its Columns first-cycle check), now plans with `trajectory_node`'s live shape, latched once per goal off `trajectory/status`; every install or check request asserts it and a mismatch is refused `RELEASE_ACC_STEP` before any solve. See `2026-12-05-nomination-release-shape.md`.
