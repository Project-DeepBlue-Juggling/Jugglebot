---
id: BUG-197
kind: bug
title: A waiting human_catch goal survives a FAULT and is live when the operator re-arms
status: in_progress
created: '2026-12-07'
updated: '2026-12-10T05:56:56Z'
owners: []
priority: medium
effort: xs
hardware: robot
owner: hands
radius: local
diagnosis: confirmed
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-07-sitting-debrief.md
- logbook/2026-12-10-hop-branch-lands.md
filed_by: claude
night_skip: owner-session
night_skip_on: '2026-12-10'
night_skip_note: Fix 7ddf372a (and BUG-201's) is on the held branch offline/fixes-2026-12-07-hop; it lands with that branch.
---

A human_catch goal that is WAITING survives a FAULT and is live when the operator re-arms.

## Evidence (2026-12-07)

- _hc_service (skill_node.py:7659 onward) runs the human_catch Attempt between executors (OPENING, RETURNING, WAITING at :7704, HOLDING). It never reads a machine fault or a Guard latch.
- ABORTED_FAULT exists only inside SkillExecutor.tick (executor.py:5527, :5641, :5655, :5824), which runs only while an executor is live.
- A WAITING goal survived the Fault, Stow, BOOT and Idle at 11:34:10, and was live when the operator re-activated at 11:34:34 onto a still-faulting bus. It ended only when the owner cancelled it at 11:34:53.97.

## Fix (not a threshold)

At the top of _hc_service, after the closing and live-executor checks, end the Attempt ABORTED_FAULT through _hc_end_in_lock when Observations.machine_fault or guard_latched is set. One predicate, shared with the executor. Pin it with a test that raises a Fault while a goal is WAITING.

## Sitting

- setup: level, armed
- why: Check on the robot that a human_catch goal waiting between lobs ends when the machine leaves TRAJECTORY mode and is not live after the Stow and a new Activate. The Fault half (ABORTED_FAULT) has no operator control that raises it (the GUI cannot raise a Soft E-stop) and stays covered by tests only.
- do:
  - Start a human_catch goal, let it reach HUMAN-CATCH-WAITING, throw nothing.
  - In the GUI hold IDLE while it waits (the Platform Stows).
  - After the Stow, Activate again and check no goal is live.
- pass: the goal ends at the IDLE hold with an end line naming ABORTED_MODE_CHANGED, nothing is planned or installed after it, and after the new Activate no goal is live (the send_goal terminal has returned and no HUMAN-CATCH line follows).
- record: the end line and its clock time against the time of the IDLE hold, and the last HUMAN-CATCH line of the log after the new Activate.
- minutes: 8

## Progress

- 2026-12-07: Fixed on offline/fixes-2026-12-07-hop: _hc_service ends a goal between executors ABORTED_FAULT on a Fault or Guard latch (ABORTED_MODE_CHANGED out of TRAJECTORY), before any plan; unflown
- 2026-12-09: its fix (7ddf372a) deadlocked skill_node twice at the Sitting when the Robot frame went unsettled between lobs: BUG-201, fixed on the same branch at a54bd386. No Fault happened during a waiting goal, so BUG-197 itself is still unshown.
- 2026-12-10: Landed on main 2026-12-10 with the Hop branch, still unflown: no Fault has happened during a waiting human_catch goal. The Sitting section now flies main.
