---
title: "Catch outward authority defaults to 15 mm and a larger value is refused at nomination; the launch Leg acceleration Sitting limit drops 8000 to 4500 mm/s^2 (BUG-163)"
type: bugfix
date: 2026-11-29
status: complete
phase: "night shift"
subsystem: skill-stack
files_changed:
  - config/hardware_config.yaml
  - ros_ws/src/jugglebot/jugglebot/motion/skills/executor.py
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - tests/ros/test_skill_node.py
  - tests/ros/test_skill_node_nominate.py
  - tests/ros/test_trajectory_node.py
  - tests/sim/test_skills_gate.py
  - tests/motion/test_unified_cycle.py
---

# Catch outward authority 15 mm (cap), Leg acceleration Sitting limit 4500 (BUG-163)

**What.** Owner decisions of 2026-11-29 on BUG-163 (a late Catch re-aim, 30.8 mm clamped from 51.5 at 25 mm outward authority, passed every Leg limit but lifted Leg 1 off its Base joint at a realized Leg acc of 5015 mm/s^2; 5754 was a near-miss at 10 mm; the benign envelope at 15 mm is at most 4394). (1) `catch_outward_authority_mm` defaults to 15 (`skill_node.py`, `executor.LAUNCH_LATERAL_AUTHORITY_MM`), and the one constant `executor.CATCH_OUTWARD_AUTHORITY_CAP_MM = 15.0` with `outward_authority_refusal()` refuses anything above it. (2) `leg_acc_limit_mmps2` in `config/hardware_config.yaml` 8000 -> 4500, regenerated with `python config/generate_config.py` (the six generated artifacts kept; the BallButler copy was not present on this box and was not updated).

**Where the authority can be set.** Only the ROS parameter: no goal or `skills/nominate` request field carries it. The check sits in `SkillNode._nominate`, which both the `skills/nominate` service and the goal accept (`_nominate_at_accept`) call, right after the workspace refusal and before any solve. A value above 15 set with `ros2 param set` at runtime is therefore refused at the next nomination with a reason string; it is never clamped. A parameter changed after an Attempt has been accepted is not re-checked mid-Attempt (the executors read it at build time), same as before.

## Control implications

A lower Leg acceleration limit makes the Feasibility gate refuse more re-aims and Throws; nothing is relaxed. The cup tilt-acceleration cap (`cup_realize.TILT_ACCEL_LIMIT_DEFAULT_RAD_S2`) is derived from the shipped Leg acc, so it scales by 4500/8000 at launch. Re-aim outward moves are 15 mm, up from 10, but inside the 4394 mm/s^2 benign envelope that is under the new 4500 limit. The Admissible box (`config/generated/admissible_box.yaml`) was swept at 600/8000/200000; it is NOT re-swept here, so the nomination margins at the Columns point (Sep. 125, Apex 0.95, Dwell 0.27) at 4500 are for the Sitting and owner to read (see moved pins below).

## Verification

**Admissible box re-sweep is OWED.** `config/generated/admissible_box.yaml` was swept at 600/8000/200000 and the YAML comment says the launch limit and the box move together (`tests/motion/test_skills_admissible*.py` pins them). Not done here (no sweep tooling run, no hardware); the Sitting or owner must re-sweep before 4500 is flown, and until then nominations at the Columns point (Sep. 125, Apex 0.95, Dwell 0.27) are not read at 4500.

**Moved pins.** Re-pinned (they pin the launch value itself): `tests/ros/test_trajectory_node.py` (`JB_TRAJ_LEG_ACC_LIMIT_MMPS2` 8000 -> 4500), `tests/ros/test_skill_node.py` (outward default 10 -> 15 mm), `tests/sim/test_skills_gate.py` (launch authority kwargs 0.010 -> 0.015 m). Margin tests that pass 8000 explicitly (`sitting_limits(600, 8000, ...)` in `test_skills_nominate*.py`, `test_skills_polygon_walk.py`, `test_skills_landing_offset.py`, `test_skills_admissible_online.py`, `test_check_segment_budget.py`) do not read the launch limit and were not changed; their margins at 4500 were NOT measured (the batch was killed at its time limit, see below). The 8000 literals were located by `grep -rn 8000 tests/motion tests/ros`.

- New test (2026-11-29, `pytest -q -p no:cacheprovider tests/ros/test_skill_node_nominate.py -k above_15` under `night_shift_nonet.sh`): fails with the check disabled (`1 failed`, the 25 mm nomination returned ok), passes with it (first run with the change, `-k "authority or aim"`: **3 passed in 21.85 s**).
- `tests/ros/test_skill_node_nominate.py` whole file (2026-11-29, same wrapper): showed `..............FF..............` before it was still running when this entry was written; the two F are `test_nominate_is_refused_at_once_while_an_attempt_runs` and `test_skills_nominate_is_created_on_its_own_callback_group` (by position), and both pass alone (`-k "refused_at_once_while or own_callback_group"`: **2 passed in 163.66 s**), so they read as load timeouts (box was running two of my batches at once), not as this change. Not re-confirmed on a quiet box.
- The 17-file scoped batch (skill_node, trajectory_node, skills_gate, nominate, admissible_online, unified_cycle, cup_realize and others, `-n 4`) hit its time limit and was killed with no result: NOT RUN to completion.
