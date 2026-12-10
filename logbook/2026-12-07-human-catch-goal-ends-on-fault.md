---
title: "A human_catch goal WAITING between lobs now ends ABORTED_FAULT on a Fault or a Guard latch (and ABORTED_MODE_CHANGED out of TRAJECTORY mode) before anything more is planned"
type: bugfix
date: 2026-12-07
status: complete
phase: "human_catch, between-executor machine checks"
related_issues: [BUG-197]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - tests/ros/test_skill_node_human_catch.py
---

# A waiting human_catch goal ends on a Fault

**What.** `SkillNode._hc_service` runs a human_catch Attempt between executors (OPENING, RETURNING, WAITING, HOLDING) and never read the machine: the Fault checks live only in `SkillExecutor.tick`, which runs while an executor is live. On 2026-12-07 at 11:34 a WAITING goal survived a FAULT, the Stow, BOOT and Idle and was still live when the operator re-activated onto a faulting bus; only the owner's cancel ended it. The new `_hc_machine_end` runs on every between-executor tick, after the closing and live-executor checks and before any plan is compiled. It reads the executor's own `Observations` (`_observations`) and ends the way the executor's tick does: `machine_fault` or `guard_latched` -> `ABORTED_FAULT` with `ex.fault_cause` wording (BUG-187: a host recovery reads "a host recovery is in progress", never "Teensy guard latched"), a machine out of TRAJECTORY mode -> `ABORTED_MODE_CHANGED`. Both codes are in `CLOSING_EXCLUDED_END_CODES`, so a goal left at a Tilt gets no level REST, only the Tilt note.

**Why the mode-change branch too.** The brief named the Fault; the executor's tick also ends on a mode change, and a goal that misses the ERROR status (a stale status across the Stow) would otherwise still survive into a re-arm. No threshold is added: the predicates and the staleness windows are the executor's.

**Verification.** 2026-12-07, `pytest -q tests/ros/test_skill_node_human_catch.py -k waiting_goal`: 5 passed; with the call removed, 4 of the 5 fail (the healthy-goal control passes both ways). `pytest -q tests/ros/test_skill_node_human_catch*.py` (before the tests were added): 116 passed. Gate: see the branch's final `./run_tests.sh --full` triple in the commit of BUG-198.
