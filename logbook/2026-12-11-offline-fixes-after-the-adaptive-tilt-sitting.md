---
title: "Offline after the Sitting of 2026-12-10: a lost Catch now gets its verdict from the Cup sensor's own reads, once per Ball (BUG-183, BUG-204, I-CATCH-10); a human Catch with a well-covered empty window is a miss, not 'not confirmed'; a tilted human Catch can rest on the Cup's axis line behind human_catch_axis_rest (BUG-207, I-LEVEL-6, default off); the rim-distance probe is repaired."
type: investigation
date: 2026-12-11
status: complete
phase: "Human Catch"
related_plan: human-partner-juggling.md
related_issues: [BUG-183, BUG-204, BUG-207, IDEA-16, IDEA-34]
files_changed:
  - ros_ws/src/jugglebot/jugglebot/motion/skills/executor.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/human_catch.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/schedule.py
  - ros_ws/src/jugglebot/jugglebot/motion/skills/INVARIANTS.md
  - ros_ws/src/jugglebot/jugglebot/skill_node.py
  - sim/human_catch_gate.py
  - tools/probes/cup_frame_ball_track.py
  - tests/motion/test_skills_executor.py
  - tests/motion/test_skills_executor_human_catch.py
  - tests/ros/test_skill_node.py
  - tests/ros/test_skill_node_human_catch_tilt.py
  - tests/sim/test_human_catch_axis_rest.py
  - tests/sim/test_cup_frame_ball_track.py
---

# Offline fixes after the Sitting of 2026-12-10

## Summary

Four units, built in separate worktrees and combined on one branch, plus two read-only studies. Nothing here has flown.

## A lost Catch gets its verdict (BUG-183, BUG-204)

**Diagnosis.** In the Columns Attempt of 2026-12-10 the Ball was lost at the Catch of skill 74. Its Cup evidence window read NOT LIVE only because liveness counted telemetry messages against 100 Hz (47 of about 60, 0.78 against the 0.8 floor). The Cup sensor itself is read every 20 ms and telemetry repeats each read: counted by `ball_held_stamp` the window held 27 of 30 reads, largest gap 40 ms, every one EMPTY. The abstention let the next Throw go out from the empty Cup. BUG-204 is the same Ball judged twice: its next Catch is already dispatched at the first verdict, so that window fires a second MISSED_CATCH and rewrites the end message.

**Fix.** One enforcement point, `executor.seat_window_live`, used by the Catch verdict and by the empty-Cup relabel. A window is live if the telemetry test passes or the sensor's distinct reads do (at least 0.8 of 50 Hz, no gap between reads over 0.05 s). The read rule only adds liveness, and a SEATED sample still vetoes. Once a Ball has its verdict its later Catches take no second one, and the end message names the Catch that lost the Ball. Invariant I-CATCH-10.

**Evidence it cannot end a good Attempt.** Replayed over the bags of 2026-12-09 (18:58 and 23:12) and 2026-12-10: 0 of 823 held windows lacked a SEATED sample, so the rule cannot fire on them. It gives a verdict on 8 of the 12 empty windows that had read NOT LIVE.

**What it does not do.** The Catch after the lost one is already installed, so one empty Catch and Throw stroke still runs; the Attempt stops one Throw earlier than before. A separate path is not fixed: on 2026-12-09 at 19:21:23.9 a lost Catch was vetoed by two stale SEATED samples of the previous Ball at the window's opening.

## "Not confirmed" human Catches

Of four lobs counted "not confirmed" on 2026-12-10, three (52, 109, 151) were misses whose windows failed only the gap test (51 to 68 ms against 50 ms, coverage above 0.8, no SEATED sample), and one (61) was a Catch whose window the Cup history had not yet reached at the single tick that read it. In `_decide_pending_catches`, for human Catches only: a well-covered window with no SEATED sample is a miss even when the gap test fails, and a window the history does not cover yet is asked again for up to 0.08 s after its close (the existing 0.03 s and 0.05 s constants). Thin coverage still abstains. No numeric constant changed. A seated Ball reads SEATED for 29 to 43 consecutive samples in that log, so a 68 ms gap cannot hide one.

## The axis-line rest (BUG-207)

With `human_catch_axis_rest` true (default False, read at goal start like `human_catch_adaptive_tilt`), a tilted human Catch rests on the line through the touch-down along the Cup axis, so the Platform no longer slides as the Cup descends. `executor.catch_rest_choice` is the one place the rest is chosen; a re-aim re-derives it from its own Landing; `_hc_note_terminal` records where the Cup actually rests so the goal-end level REST levels in place. The RETURN REST, the I-LEVEL-5 seam and the rollback are unchanged. Invariant I-LEVEL-6.

When the axis rest would fall outside the 150 mm box, that Catch rests at its Landing as today (`HUMAN-CATCH-AXIS-REST-FALLBACK`, once per Throw), so the switch does not add SETTLE_SITE refusals.

Replay of the 103 lobs of 2026-12-09 (`sim/human_catch_gate.py --axis-rest`, 2026-12-11):

| Goal | Planned, off | Planned, on | Slide after touch-down, off | on |
|---|---|---|---|---|
| Fixed 8 deg | 93 | 93 (18 fall back) | 20.1 mm | 0.2 mm |
| Adaptive | 93 | 92 | 20.4 mm | 0.2 mm |
| Level | 87 | 87 | identical | identical |

The one adaptive lob lost (lob 40) is a MARGIN refusal: its peak acceleration after touch-down rises from 4502 to 5158 mm/s2. What remains with the switch on is the Platform braking the lateral speed the Catch carries at touch-down (about 7 mm, 12 mm at most), which is there with the switch off too. The goal-start nomination does not know the switch and still checks today's rest.

## The rim-distance probe

`tools/probes/cup_frame_ball_track.py` failed its frame check on the bag of 2026-12-10. Tilt was not the cause: the Cup frame already follows the Platform pose. A seated Ball is occluded, so the "resting" Ball was the last visible marker of a Ball still rolling (24 mm RMS; 20.5 mm on the whole 2026-12-09 population). The probe now validates on the Hand's own marker, Level and tilted separately (RMS 1.2 to 2.5 mm on both bags, tolerance 10 mm), reads the launch log's own timestamps, follows the Ball into the Cup, and labels a log-caught lob CAUGHT. The old resting-Ball test is kept as information (67 % and 72 %, under its 80 % bar). Rim classes within about 25 mm of a boundary remain soft.

## Study: the three aim misses of 2026-12-10

Lobs 52 and 151 were late Fits (119 mm off at plan time for lob 52, still 43 mm at 0.25 s lead); a re-aim at the last admissible revision would have left 63 and 42 mm. Lob 78 was the highest and longest throw of the day (2.5 s flight); its final Fit stayed 132 mm from the truth. The log's `fit_err_plan_mm` compares the plan Fit with the final Fit, not with the truth, so it read 3 mm there. Over the 63 lobs with a truth line the learned correction still helps: aim error 28.9 mm mean with it, 52.1 mm without (26.2 against 49.0 median), and the same near the box edge.

## Study: the Level goal's return REST

The debrief's reading ("undoes Banking at 837 deg/s2") was wrong. The Platform is already Level when the return starts; the REST itself banks an empty Cup by 0.6 to 1.0 deg, and 837 deg/s2 was a raw 10 ms second difference (249 median smoothed, planner cap 301). Against the limits the return runs at 31 % of the Leg acceleration limit (43 % at most), 5.6 A of 20 A, 2 mm tracking error, through the same gate as every Segment. A Columns Throw is about twice as hard. No harm was found. Turning Banking off for a Level return (the Cup is empty) would cut the acceleration about five times at the same duration; that is an owner decision and is not made here.

## Discussion

**Liveness by reads, not a looser threshold.** BUG-183 could have been closed by lowering the 0.8 coverage floor. That would have weakened the guard for every window. Counting the sensor's own reads measures the same thing the floor was meant to protect (did the sensor look often enough) without the telemetry's jitter, and the replay shows no held window it could misjudge.

**The fallback keeps the slide on edge lobs.** The alternatives were clipping the rest to the box (the Cup would stop off its axis line, a third behaviour) or accepting eight more refusals in 103. The fallback keeps exactly two behaviours, both already understood.

**Two units met in one function.** The verdict fix and the "not confirmed" fix both change how `_decide_pending_catches` decides liveness. The merged rule is `seat_window_live` first, then the human-only waiver of the gap test.

## Verification

Full gate (`flock /tmp/jugglebot-tests.lock ./run_tests.sh --full -q`, run 2026-12-11 on the combined branch): parallel 992 s, serial 78 s, total 1070 s, with **one failure**, `tests/sim/test_map_items_rated.py` (BUG-203 was closed on `main` without an effort rating; not this change). After rating it, `flock /tmp/jugglebot-tests.lock pytest tests/sim -q -n 4 -k "map or logbook or docs or plans or legacy"` (2026-12-11): 851 passed, 45 skipped in 45.30 s. No code changed after the gate run. One audit pass over the combined diff (2026-12-11): 0 behaviour-affecting findings; two narrative findings applied, three left (comments that still call the rest override `reload-only`, no test combining the two verdict rules, the fallback log note is written when the terminal is built).
