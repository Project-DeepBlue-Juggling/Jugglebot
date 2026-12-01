---
title: "human_catch (FEAT-74 P6): the held Tilt and a fixed Banking scale ride the InstallSegment wire; node parameters human_catch_tilt_deg, _tilt_az_deg, _banking_scale; a stale Hand reading at the end levels over PRETILT_S"
type: feature
date: 2026-12-01
status: complete
phase: "FEAT-74 P6"
related_plan: tilted-frame-cup-solver.md
related_issues: [FEAT-74, IDEA-32]
files_changed:
  - ros_ws/src/jugglebot_interfaces/srv/InstallSegment.srv
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - ros_ws/src/jugglebot/jugglebot/trajectory_node.py
  - ros_ws/src/jugglebot/jugglebot/juggle_request.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/schedule.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/executor.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/nominate.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/human_catch.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/segments.py
  - tools/probes/columns_golden.py
---

**What.** `InstallSegment.Request` gains four fields, appended last: `fixed_tilt_set` / `fixed_tilt_rad` and `banking_scale_set` / `banking_scale`. skill_node writes them only for a non-default terminal, so a level, full-Banking CATCH encodes field for field as before (pinned in `test_skill_node_check.py`). trajectory_node decodes them onto `CatchTerminal` (flag false = None / 1.0) and refuses a malformed one by name.

**Parameters (owner D1, decision 4).** `human_catch_tilt_deg` (0.0), `human_catch_tilt_az_deg` (36.0) and `human_catch_banking_scale` (1.0), read at goal start and validated by the policy. The goal nomination and `/skills/nominate` (keys `tilt_deg=`, `tilt_az_deg=`, `banking_scale=`; a present 0 is 0) use them. The Banking ladder stays sim only: no parameter turns it on. One `HC-ATTITUDE` line per goal names the Tilt, azimuth and effective Banking (off at a Tilt).

**Refusals.** `FIXED_TILT_NOT_ON_WIRE` and `BANKING_SCALE_NOT_ON_WIRE` now fire only when the built interface lacks the field (jugglebot rebuilt, jugglebot_interfaces not).

**Closing REST target (follow-up).** P4's closing level REST went out with no target attitude (`rest_tilt_set` false), so trajectory_node ramped to level without a target, while the nomination's step 3 plans an explicit (0, 0) slew. It now sends `rest_tilt=(0, 0)` with the flag set (`_hc_rest_schedule(level_target=True)`), as Columns' DECAY REST does. Margins at 600/8000 (`temp/probes/p6_level_rest_probe.py`): no target 0.468 / 0.474 / 0.458 at 4 / 8 / 12 deg; explicit at the live 1.5 s 0.968 / 0.936 / 0.905; the nominated 1.0 s 0.952 / 0.904 / 0.857. A test pins the request against step 3.

**Decision 8.** At the end of a tilted Attempt a stale Hand reading no longer refuses the level REST: it is sized to `PRETILT_S` 1.0 s with one WARN. The nomination plans that REST from 4, 8 and 12 deg (pinned). If it is still refused, `HC-LEVEL-ON-END refused` and the end line name the Tilt, as before.

The fallback cannot run after a fault that may leave the Hand mid-stroke: `_hc_close_decide` commands nothing on the excluded codes (`LANE_REFUSED`, `ABORTED_FAULT`, `ABORTED_MODE_CHANGED`), so the level REST, and with it the fallback, follows only ends whose last Segment came to rest (pinned by `test_the_stale_hand_fallback_never_runs_after_an_excluded_end`).

**Review follow-ups.** `/skills/nominate` refuses `tilt_deg`, `tilt_az_deg` and `banking_scale` for any Pattern but human_catch (accepted and ignored, a dry run could read as tilted); an out-of-range override is a clean `COMPILE` refusal. The field-presence probe runs only for a CATCH carrying a Tilt or partial Banking, once per Request class. Version-skew guard, modelled on `CHECK_NOT_HONOURED`: an accepted reply to a CATCH that set either flag ends with `segments.honoured_suffix` of the values trajectory_node decoded; if it does not, skill_node refuses the install or check as `TILT_NOT_HONOURED` and logs the relaunch remedy. Default requests and their replies are unchanged. The suffix is added after the install returns, so the solve and the wire deadline are not touched. An old emitter may already be streaming that CATCH; the refusal ends the Attempt and the next REST splices from the live state. Relaunching every node after `colcon build` stays the rule.

**Decisions 7 and 9 (no code).** HOLDING keeps the Tilt. The goal ends when the level REST's executor retires, on its install tick, while the Platform levels. A Stop mid-Catch holds the Tilt until touch-down + 0.125 s (I-PLAN-9's floor) plus the Catch's own verdict, then levels.

**Verification.** 2026-12-01, `flock /tmp/jugglebot-tests.lock pytest -q -n 4 --dist loadfile` over the 15 scoped files (install_segment, skill_node human_catch x4, check, nominate, trajectory_node, polygon; motion nominate_human_catch, human_catch x4, columns_rotating_wiring): 628 passed, 19 failed (tests still forcing the Tilt or expecting the wire to refuse; updated). The rerun of the three files with failures (`test_skill_node_human_catch.py`, `_tilt.py`, `test_install_segment.py`, same date and lock): 173 passed. `tests/motion/test_skills_schedule.py` plus the logbook, docs-link and glossary tests: 245 passed. `python tools/probes/columns_golden.py --check`: OK, 227 cases identical. After the review follow-ups (2026-12-01, same lock and flags): test_skill_node_check, test_skill_node_human_catch_tilt, test_skill_node_nominate, test_install_segment: 237 passed; the other scoped files plus tests/ros/test_skill_node.py, test_skills_schedule and the logbook, docs-link and glossary tests: 1129 passed; golden OK, 227 identical.
