---
title: "FEAT-74 P4: I-PLAN-19, a human_catch Attempt held at a Tilt ends Level; SkillNode._hc_close is the one release of its ctx and levels in place on every exit but the excluded codes"
type: feature
date: 2026-12-01
status: complete
phase: "FEAT-74 P4 offline"
related_plan: tilted-frame-cup-solver.md
related_issues: [FEAT-74]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/executor.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - tests/ros/test_skill_node_human_catch_tilt.py
  - tests/motion/test_skills_executor_human_catch.py
subsystem: [skills]
tags: [human-catch, tilt, invariant]
---

**What.** `SkillNode._hc_close(ctx, code, message)` is now the only code that releases a `human_catch` ctx: the Throw count, `_hc_end_in_lock` (plan error, unschedulable return), both ending branches of `_hc_on_retire`, and the shared `_end_attempt` / `_stop_attempt` (through `_release_reload_ctx`).

**At a Tilt.** When the last accepted terminal is not level, `_hc_close` keeps the ctx and records the exit; `_hc_service` swaps in a level REST at that terminal's xy on the tick (since the P6 follow-up, with an explicit level target `rest_tilt=(0, 0)`: the smooth slew the nomination plans, see `2026-12-01-human-catch-tilt-on-the-wire`), dispatched no earlier than I-PLAN-9's decay instant (a REST terminal: its arrival), and the exit's own end line prints when it retires. A refused level REST logs `HC-LEVEL-ON-END refused` once; `LANE_REFUSED`, `ABORTED_FAULT` and `ABORTED_MODE_CHANGED` command nothing. Both name the Tilt and the remedy on the end line.

**Why.** No exit may leave the Platform tilted before P6 lets a goal hold a Tilt. `_plan_closing` now says once when a held CATCH has no level REST after it (no behaviour change).

**Tilt 0.** `_hc_close` releases at once, so every exit matches the pre-P4 tree: same calls, end lines, codes and done tick (goldens recorded on the base tree).

**Review follow-up.** Tilt 0 now returns at the top of `_hc_note_terminal`, so no terminal is recorded and no executor read on the tick path. A level REST installed and then ended with its own code (a fault on the install tick) is no longer a clean end: the code becomes the goal's if the exit's was empty, one `HC-LEVEL-ON-END ended` ERROR is logged and the end line names the Tilt.

**Hold order.** `_end_attempt`, `_stop_attempt` and the tick call `_maybe_hold_pending_event` after an END. It acts only on a pending release or on a forced hold. Every accepted human_catch install clears the pending release (`t_release_mono` 0.0), and only `LANE_REFUSED`, an excluded code, forces a hold. So no hold or stop REST precedes a level REST, and the resume tolerance never applies to it. A test pins this for each levelled exit.

**Verification** (2026-12-01): `pytest tests/ros/test_skill_node_human_catch*.py tests/ros/test_skill_node.py tests/motion/test_skills_executor*.py tests/sim/test_night_shift_gate.py tests/sim/test_no_legacy_item_ids.py tests/sim/test_docs_links.py tests/sim/test_logbook_front_matter.py -q -n 4 --dist loadfile`: 1198 passed in 788.7 s. Same command after the review follow-up (2026-12-01): 1206 passed in 803.1 s. Not run: `./run_tests.sh` (the main session's gate).
