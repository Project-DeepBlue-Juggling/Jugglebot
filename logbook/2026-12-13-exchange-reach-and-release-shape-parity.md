---
title: "A Partner point beyond the 700 mm reach is thrown toward at the limit instead of refused (FEAT-83, owner decision), and the nomination is tested at the launch file's release shape (BUG-224, main's half)"
type: feature
date: 2026-12-13
status: complete
phase: "Offline after the Sitting of 2026-12-13"
related_plan: human-partner-juggling.md
related_issues: [FEAT-83, BUG-224, IDEA-16]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/skills/exchange.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/human_catch.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/nominate.py
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - tests/ros/test_skill_node_nominate_launch_parity.py
---

# Exchange reach clamp and release-shape parity

## What and why

At the Sitting of 2026-12-13 four Catches were not returned: the owner stood 705 to 747 mm from the wait Site and the stand-still Throw back refused past 700 mm (`EXCHANGE_POINT_TOO_FAR`). Owner decision the same day: throw toward the stand as far as the Throw reaches; the owner moves a hand to catch it.

- **Reach clamp (FEAT-83).** `exchange.clamp_partner_point` runs in `HumanCatchPolicy.begin_throw` before the bounds check and the planner. A Partner point past 700 mm is aimed at 700 mm on the same bearing, same height. The 700 mm number is unchanged, and so are the too-near, keep-out, height and Apex refusals.
- The clamped Throw is the Throw already admitted for a person standing exactly at the limit, so the motion envelope is not new.
- One `HUMAN-EXCHANGE-POINT-CLAMPED` line per clamped Throw. The result line counts them. The miss is scored against the clamped aim and says so. `nominate.walk_exchange` clamps the same way. I-EXCH-1 is updated.
- **Release-shape parity (BUG-224, the part on `main`).** New `tests/ros/test_skill_node_nominate_launch_parity.py` reads the `release_acc_step` default from the launch file and nominates `human_exchange`, the Columns working point and `human_catch` through the node at that shape, asserting success.
- Correction to the debrief: `plan_magazine` ignores its `cfg` (closed form, no release-shape input), so the stand-still nomination on `main` never differed between shapes. `walk_exchange` now passes the config anyway. The joined walk's half of BUG-224 is on the held branch.

Unflown. FEAT-83 flies with IDEA-16's exchange goal.

## Verification

- 2026-12-13, `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full` on the branch tip (idle box): parallel **13459 passed, 69 skipped, 1 xfailed in 1079.63 s**; serial **18 passed in 65.34 s**; RESULT: PASS.
- An earlier run the same day on a box at load 30 to 49 failed 1 + 5 tests (a seeded scatter test and five `rclpy_smoke` timing tests); all pass on the idle box.
