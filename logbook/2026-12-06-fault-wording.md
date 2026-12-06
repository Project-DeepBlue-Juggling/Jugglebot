---
title: "A host recovery is not a Guard latch, a wild release is not a ball left in the Hand: two end-text fixes (wording only)"
type: bugfix
date: 2026-12-06
status: complete
phase: "sitting 2026-12-06 debrief, observability"
related_plan: ""
related_issues: []
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/skills/executor.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - ros_ws/src/jugglebot/jugglebot/trajectory_node.py
  - tests/motion/test_skills_executor.py
  - tests/ros/test_hand_lane_stall_host.py
  - logbook/2026-12-06-fault-wording.md
  - logbook/INDEX.md
---

# Two end-text fixes, wording only

**What.** (A) `teensy_bridge_node._published_fault_state` publishes `RECOVERING` for a Hand-jam recovery or a
guard-recovery park on a firmware that reads NONE; the executor's `ABORTED_FAULT` end text and trajectory_node's
log and refusal text called that a Teensy Guard latch (it inflated the "no Guard latch after any STOP" pass line).
With `fault_state == RECOVERING` the text now says a host recovery is in progress (Hand jam or guard-recovery
park), no firmware Guard latch; firmware states keep the Guard-latched text. `Observations` gained
`guard_fault` (default `''`, the old text), which `skill_node` fills from `/link_status`. (B) A Throw whose
Tracker fit landed in the release band but outside the identity bound (221 and 350 mm on 2026-12-06) ended
`ABORTED_NO_RELEASE` "never left the hand"; the text now says "left the hand wild: landed N mm from the Site
(identity bound 200 mm)". INVARIANTS.md § 8 row amended first.
**Why.** Debrief readers were told a firmware latch had happened when it had not, and that a Ball never left the
Hand when it had flown wild.
**No behaviour change.** Same end codes (`ABORTED_FAULT`, `ABORTED_NO_RELEASE`), same conditions, same dropped
row and stop path, no threshold, no timing; the wild fit still confirms no release.

**Verification.** Full-tier gate on the integration branch offline/fixes-2026-12-06-int-audit at d94f529e (this change merged with the other four of 2026-12-06), run 2026-12-07, `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full`: parallel phase 13,012 passed, 58 skipped, 1 xfailed in 1008.51 s; serial phase 18 passed; RESULT PASS. An earlier run on 863b64ad (2026-12-07) failed with 222 failures in four classes, each fixed on the branch before this run. Not yet flown.
