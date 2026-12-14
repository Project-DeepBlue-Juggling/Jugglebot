---
title: "Catch verdict: a SEATED sample before the landing minus 0.10 s no longer vetoes a miss, because it belongs to the previous Ball leaving the Cup (BUG-230)"
type: bugfix
date: 2026-12-15
status: complete
phase: "Night Shift 2026-12-15"
related_issues: [BUG-230]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/skills/executor.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - tests/motion/test_skills_executor.py
  - logbook/2026-12-15-catch-verdict-ignores-the-previous-balls-tail.md
  - logbook/INDEX.md
---

# A SEATED sample left by the previous Ball no longer vetoes a lost Catch (BUG-230)

**Problem.** The MISSED_CATCH window opens 0.10 s after the previous release, and any raw-SEATED sample in it vetoed the miss. In the 2026-12-14 Sitting (launch `2026-12-14-18-18-54`), the Ball 2 Catches at skills 29 and 31 of the second `ABORTED_NO_RELEASE` Attempt were lost after throw 28's mid-air collision. Their windows were live but held 1 and 2 SEATED samples, first at +0.018 s and +0.007 s from the window open. Those samples were Ball 1's raw bit still reading SEATED about 0.107 s after its release. Both verdicts abstained, the empty Cup threw twice, and the Attempt ended `ABORTED_NO_RELEASE` at throw 32.

**Fix.** On a release-anchored window, only SEATED samples from `L - CAUGHT_LEAD_S` onwards count toward the veto. That is the lead the OUTCOME ladder already uses. Liveness is still judged over the whole window. Human Catches, which open at their stated `catch_open_abs_s`, are unchanged. When this rule removes the only SEATED samples, the executor logs a `CATCH-EVIDENCE-EARLY-SEATED` line. I-CATCH-8 in INVARIANTS.md now says this, so the branch waits for a day Session. Why a true Catch cannot be read as a miss: a Ball cannot seat before it arrives (earliest measured seat is 48 ms before the crossing), and a held Ball reads SEATED until its carried release. `test_bug230_every_true_catch_with_the_tail_is_still_caught` pins this. It runs 20 Columns Throws with seats starting at L - 0.08 s and at L + 0.25 s, and every release leaves the same SEATED tail. The result is zero MISSED_CATCH.

**Flight consequence.** The verdict instant does not change: carried release + 0.15 s. So the lost Catch's own carried Throw is still an empty stroke (I-CATCH-10). The Attempt now ends `MISSED_CATCH` at that Catch and names the lost Ball. The existing survivor tail then catches the other Ball and rests. On 2026-12-14 this would have ended the Attempt at skill 29, before throw 31 and the empty throw 32. Seat times on Feed lines now also exclude the previous Ball's samples.

**Only half the hypothesis holds.** The first end, "throw 21/21 never left the hand", is a different mechanism. Skill 20 lost Ball 1 (throw 19 landed 115 mm off). Skill 20 carries the Stop, a `shadow_landing` Throw, so `_register_catch` never arms its verdict by design (report_a1 Q3). The launch log has no CATCH-EVIDENCE line for skill 20. That end is not changed here.

## Verification
- 2026-12-15, before the fix: `python -m pytest tests/motion/test_skills_executor.py -q -p no:cacheprovider -k bug230` gave **1 failed, 1 passed**. The reproducer abstained at the lost Catch on 1 SEATED sample at +0.007 s and ended `ABORTED_NO_RELEASE`.
- 2026-12-15, after the fix, same command: **2 passed**.
- 2026-12-15, scoped run: `python -m pytest tests/motion/test_skills_executor.py tests/motion/test_skills_executor_human_catch.py tests/motion/test_skills_executor_beats.py tests/motion/test_records.py tests/motion/test_catch_tilt_vs_hold_probe.py tests/motion/test_feed_catch_bag_probe_regex.py tests/motion/test_joined_exchange.py tests/motion/test_skills_human_catch_policy.py tests/motion/test_skills_nominate_human_exchange.py tests/motion/test_skills_report.py tests/ros/test_ball_possession.py tests/ros/test_possession_replay.py tests/ros/test_gui_records_panel.py tests/ros/test_skill_node_human_catch_adaptive.py tests/ros/test_skill_node_human_catch_audit.py tests/ros/test_skill_node_human_catch_book.py tests/ros/test_skill_node_human_catch.py tests/ros/test_skill_node_human_catch_tilt.py tests/ros/test_skill_node_joined_exchange.py tests/ros/test_skill_node_landing_offset.py tests/ros/test_skill_node.py tests/sim/test_skills_gate.py tests/sim/test_feed_site_offset.py tests/sim/test_human_catch_adaptive_tilt.py tests/sim/test_sitting_times.py -q -p no:cacheprovider -n 4` gave **1738 passed in 238.31 s**.
- 2026-12-15, after the final docstring-only edits: `python -m pytest tests/motion/test_skills_executor.py tests/motion/test_skills_executor_human_catch.py -q -p no:cacheprovider -n 4` gave **373 passed in 12.98 s**.
