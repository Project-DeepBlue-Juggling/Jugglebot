---
title: "The skill-stack sim gate plans the launch file's release shape, and one parser serves every offline check (BUG-224)"
type: bugfix
date: 2026-12-15
status: complete
phase: "Night Shift 2026-12-15"
related_issues: [BUG-224]
files_changed:
  - sim/launch_shape.py
  - sim/skills_gate.py
  - sim/human_exchange_gate.py
  - tests/launch_shape.py
  - tests/sim/test_skills_gate_release_shape.py
---

# Skill-stack sim gate: launch release shape, one parser

## What and why

`SkillsGate` built its `SegmentConfig` with no `release_acc_step`, so the sim gate planned the module default (the step, `unified_cycle.RELEASE_ACC_STEP`) while the robot flies the launch default (continuous since 2026-12-05). That is the BUG-224 class: a green offline gate for a shape the robot does not fly.

- New `sim/launch_shape.py` is the ONE parser of `jugglebot_launch.py`'s `release_acc_step` default (`launch_default`, `launch_release_acc_step`, `resolve_release_acc_step(override)`). `tests/launch_shape.py` and `sim/human_exchange_gate.launch_release_acc_step` now delegate to it; every caller (tests/motion/test_joined_exchange.py, test_joined_upgrade.py, tests/sim/test_human_exchange_gate.py, the gate's own run_seed) is unchanged.
- `SkillsGateConfig` / `SelfTossGateConfig` gain `release_acc_step: Optional[bool] = None` (None = the launch default). The nominate CLI path resolves it into `NominationConfig` too. The existing `--release-acc-step {true,false}` flag (registered by `human_exchange_gate.add_arguments`) is passed to every config builder (the nominate path, `run_reload_gate`, `run_learn` and `run_gate`); absent = the launch default. The test pins the flag-to-override mapping (`_rel_step`) and the configs' resolution, not each of the four call sites. Gate reports and the plain table print `release_shape` (step/continuous).
- Control implication: offline only (sim gate and tests). The robot's flight path is untouched; it already flies the launch default.

## Result at the continuous shape

No existing test moved: every skills-gate, nominate, beats, online, executor, schedule and joined test passes at the continuous release with no figure or pin changed.

## Remaining

The design scripts under `tools/` probe directories still plan the module default (out of scope tonight).

## Verification

- 2026-12-15, `night_shift_nonet.sh flock /tmp/jugglebot-tests.lock python -m pytest tests/sim/test_skills_gate_release_shape.py tests/sim/test_skills_gate.py tests/sim/test_skills_gate_beats.py tests/sim/test_skills_gate_nominate.py tests/sim/test_skills_gate_online.py tests/sim/test_human_exchange_gate.py tests/motion/test_joined_exchange.py tests/motion/test_joined_upgrade.py tests/motion/test_skills_schedule.py tests/motion/test_skills_executor.py tests/firmware/test_hand_copied_constants.py tests/ros/test_skill_node_nominate_launch_parity.py -q -p no:cacheprovider -n 4`: 759 passed in 198.02 s.
- The new test file failed 4 of 5 against the unchanged `sim/skills_gate.py` (`seg_cfg.release_acc_step` was None; no config field; no `_rel_step`) and passes with the change.
