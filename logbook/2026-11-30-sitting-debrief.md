---
title: "Robot Sitting 2026-11-30 debrief: FW 53 checks and the plumb-line gravity vector passed; Ball Butler's old aim table doubles the Feed shortfall; rotating Columns and human Throws first flown; every LANE_REFUSED followed a bridge stall"
type: investigation
date: 2026-11-30
status: complete
phase: "Sitting debrief"
related_plan: learner-efficacy.md
related_issues: []
files_changed:
  - logbook/2026-11-30-sitting-debrief.md
  - logbook/INDEX.md
  - docs/records.md
  - docs/patterns.md
  - docs/project-map.md
  - docs/runbook.md
  - map/sheets/2026-11-30-robot.results.yaml
subsystem: [skills, learner, ball-butler, can-bridge, tracking]
tags: [sitting, debrief, columns, columns_rotating, human_catch, plumb-line]
---

## Summary

One Sitting, flown from sheet `2026-11-30-robot` (38 steps, three launches, all on main, can-bridge v53): 38 goals, of which 7 Columns Attempts completed 20/20, 22 ended MISSED_CATCH, 3 LANE_REFUSED, 2 NO_ADMISSIBLE_COMMAND, 2 REJECTED_NO_BALL, and 2 were `human_catch` goals. Verdicts were derived from the logs and bags and confirmed once by the owner, who flipped FEAT-69 and FEAT-27 to pass.

| Item | Step | Verdict | What was measured |
|---|---|---|---|
| BUG-122 | 9 | pass, closed | Homed flag cleared 93 ms after an E-stop button press at Stow; Fault, BOOT, Homing with no Idle |
| FEAT-69 | 10 | pass (owner flip from inconclusive), closed | Reboot refused at the Active pose, accepted at Stow; `legs_held` none; the 190 ms clause is unmeasurable (bound 166 ms) |
| FEAT-27 | 20 | pass (owner flip from a marginal fail), closed | Plumb vector (8.2, 17.8) mm/s^2 accepted, 0.53 mrad from the reference (band 0.5); vector on 79/81 Catches, off 44/49; re-aims per Catch 1.04 on, 0.98 off |
| BUG-78 | 19 | inconclusive | No Guard latch, planned Leg acceleration at most 4758 of 5200 mm/s^2; the 3.5 deg tilt bar cannot hold with the 10 deg receive hold; no Base joint note |
| BUG-163 | 19 | inconclusive | Acceleration bar met, yet the owner saw Leg 2 almost separate in launch 3 Attempt 3 under the same bar |
| BUG-75 | 23 | fail | 18 SECOND-WINDOW lines, fence counts 0 and 0, but 3 fenced Catches were then missed (not caused by the fence) |
| IDEA-12 | 26 | fail | 10 deg per Beat: longest run about 18 real Catches, 36 asked; two Attempts ended LANE_REFUSED |
| IDEA-16 | 29 | fail | 5 of 15 and 7 of 15 lobs Caught, 10 asked |
| BUG-160 | 37 | fail | Ball 2's Feed 19.5 mm short with the aim correction off (bar 10 mm); 38.1 mm short with the old table on |

No passed Item had a branch to land: BUG-122 was flown on main, and its branch `night-shift/2026-11-20-BUG-122` is superseded and was not merged. Nothing went through `tools/sitting_merge.sh`, and no rebuild was needed.

## Big picture

What went well. The two firmware 53 checks passed: an E-stop button press now forces a re-home by itself, and a drive reboot is refused while the Platform is posed. The plumb line gave a gravity vector that repeats within about 0.4 mrad between launches, and with it on Columns caught 79 of 81 against 44 of 49 with it off, matching what the owner saw. Columns completed 7 of 14 plain Attempts at 20/20, and four of six with Ball Butler's aim correction off. Rotating Columns and human Throws both flew for the first time with no safety event.

What did not. Ball Butler's old aim table makes the Feed worse: 38 mm short with it on, 19.5 mm with it off, and every Feed more than 17 mm beyond the Catch authority was lost. That one fault cost 4 of the 8 gravity-test Attempts and probably most of the turned Columns Attempts (0 of 8 completed). Rotating Columns reached 26 Catches at 5 degrees per Beat but not the 36 asked at 10. Human Throws caught 12 of 30; ten lobs of the first goal landed outside the reach box and were refused.

What it means. All three LANE_REFUSED ends followed a bridge stall of 34 to 54 ms, so the "frames on time" reading of BUG-58 is withdrawn for them, and the stalls line up with mocap_node's 1 Hz timer. The Leg acceleration bar does not predict a Leg lifting: BUG-163's point stands. Two Attempts ended on the admissibility margin with learned commands close to the Leg limit.

Next steps. BUG-160: refit Ball Butler's aim table, or trim the Feed about +20 mm in x (owner decision), before flying Columns variants again. BUG-58 and the stream-delivery Pathway: fly FEAT-72 with a stall-phase histogram; FW 54 would have ridden through all three stalls. IDEA-12: re-fly 10 degrees once the Feed is fixed. IDEA-16: tilt the Platform toward the thrower and widen what a lob may ask. BUG-78 and BUG-75: their pass lines need rewording by the owner. Five follow-up bugs are filed (BUG-167 to BUG-171).

## Discussion

**BUG-58's hypothesis is withdrawn for these events.** The Item's title says the firmware STOPs a streamed lane while frames arrive on time. In all three ends of this Sitting (launch 2, lines 5582, 14902, 15657) the bridge's setpoint loop stalled 34 to 54 ms first, the forward gap was 64.6 to 82.5 ms, and the next Knot reached the firmware 4.3 to 16.7 ms after the 70 ms Hand cover ended. The firmware stopped the Hand only; the Guard then latched Hand MAX_DEVIATION at 4.7 to 8.7 rev, measured against the plan the host kept streaming, while the Hand's encoder sat within 0.03 rev of its held command at under 7 A. So the "MAX_DEVIATION then LANE_REFUSED" the owner saw at step 26 is not a tracking deviation, not a Leg event, and not caused by the rotating Pattern (the first of the three was plain Columns). BUG-89 is confirmed as the margin class, though forwarding the dropped Knot would not have saved any of the three; FEAT-40 is confirmed (the host hold arrives 401 to 501 ms after the STOP, the Guard latches at 218 to 298 ms). New lead for FEAT-72: 120 of 709 bridge stalls in launch 2 start at the phase of mocap_node's 1 Hz timer.

**The aim correction comparison is suggestive, not a clean A/B.** Launch 3 differed from launch 2 in the aim correction only by launch argument, but the Learner had by then followed the shortfall, and launch 3's gravity vector was auto-adopted at (11.1, 17.6) before the owner set (8.2, 17.8). The Feed offsets themselves (measured from the raw ball track against Ball Butler's announced landing) do not depend on either, which is why the 38.1 mm and 19.5 mm medians are reported and the Catch counts beside them are not leaned on.

**Missed Catches.** Of 22 MISSED_CATCH ends in launch 2, 19 lost Ball 2 first: 4 Feeds not caught (step 19), 4 first robot Throws of Ball 2 lost 34 to 68 mm outward, 5 collision candidates (1 probable), 2 bounce-outs, 3 wild Throws, 4 other. Refused re-aims (38, of 3 to 15 mm each) never decided an end, so BUG-75's end-killer reading is refuted; its literal third clause still failed.

**Owner decisions, listed and not made.** (1) Guard: judge a firmware-stopped Hand against its held target, not the refused plan (limit 2.5 rev; trips at 4.7 to 8.7 rev with the Hand 0.03 rev from its target). (2) Hand grace 20 to 37 ms would have covered all three lapses, with the floor-overrun risk BUG-166 measures; not recommended alone. (3) MARGIN_FRAC, for BUG-170; not recommended on two Attempts. (4) A Feed trim of about +20 mm in x for BUG-160. (5) Reword the pass lines of BUG-78 (the tilt bar), BUG-75 (third clause) and the 190 ms clause that FEAT-69 carried.

The owner's fix scope allowed clear non-threshold fixes. None was made in this debrief: the four candidates all sit in `skill_node.py`'s goal accounting or accept path and each needs its own test and gate, so they are filed with their diagnosis (BUG-167, BUG-168, BUG-169, BUG-171).

## Trapped-Ball scan

`tools/trapped_ball_finder.py` on the three bags (reports `temp/logs/trapped_2026-11-30_*.txt`). Launch 1: nothing. Launch 2: two Hand stalls with TRAPPED MARKER COINCIDES, 20:09:24 at 71.5 A (Ball 283, turned Columns 45 deg) and 20:20:44 at 68.3 A (Ball 453, rotating Columns 20 deg): BUG-84 confirmed for both; each followed an inward miss of Ball 2 and cleared by itself. The two long "stalls" it lists at 20:15:50 and 20:17:00 (2 A) are a parked Hand with a stale `pos_cmd` (BUG-171). Launch 3: no stall; two under-Hand dwells of 0.9 and 2.2 s after Attempts ended.

## Paperwork

- Records and Memory: `python tools/runtime_records.py merge`, 369 Memory rows (6,430), committed first. New ledger rows: `columns_rotating` 26 of 27 and `human_catch` 5 and 7 of 15.
- Step 12 (the plumb tool on launch 1's bag) was skipped at the Sitting and run here: (6.79, 17.10) mm/s^2, window quality PASS, 1-sigma 0.01 mrad; its `FEAT-27 x/y` FAIL lines compare against the pre-recalibration config vector and are ignored as the Item says.
- Differences from the sheet: step 22 flew five Attempts (three asked), step 23 three (two asked), one extra plain Columns Attempt at 20:04 (48/49), and step 27 (20 deg) was flown although step 26's gate was not met.
- Closed: BUG-122, FEAT-69, FEAT-27. Progress notes on BUG-78, BUG-163, BUG-160, BUG-75, IDEA-12, IDEA-16, BUG-58, BUG-89, FEAT-40, FEAT-72, BUG-84, BUG-74.
- Filed: BUG-167 (Throws that never flew counted Caught after a LANE_REFUSED end), BUG-168 (hop entry accepted on a 10 s old Cup reading), BUG-169 (`human_catch done: 0/0 caught`), BUG-170 (NO_ADMISSIBLE_COMMAND with learned commands at the margin), BUG-171 (trapped_ball_finder false stall).
- `docs/patterns.md`: JP-11 gets its machine label and a 2026-11-30 rung status.
- `python tools/sitting_times.py record 2026-11-30-robot` refused and wrote nothing ("Attempt ending 19:59:52 is only 8 s inside step 19's saved_at bound"). That Attempt is step 20's first, so `--accept-borderline` would file it under the wrong step; no rows were written for this sheet.

## Estimates

No rows recorded for this sheet (see above). `python tools/sitting_times.py report`, 2026-11-30, for the Pattern flown: `columns: 2 steps, 16 Attempts, median 0.72 min per Attempt, median ratio 0.31`; launch overhead median 3.2 min over 1 launch.

## Verification

- Records commit (2026-11-30): `pytest tests/sim/test_runtime_records.py tests/motion/test_learner_replay.py tests/motion/test_memory.py tests/motion/test_plant_model.py tests/sim/test_docs_links.py -q -p no:cacheprovider`: 126 passed, 1 xfailed in 46.17 s.
- Debrief commit (2026-11-30), documentation and map files only, no code and no merge, so the named readers and not the full gate: `flock /tmp/jugglebot-tests.lock python -m pytest tests/sim/test_mapkit*.py tests/sim/test_logbook_front_matter.py tests/sim/test_logbook_index.py tests/sim/test_no_legacy_item_ids.py tests/sim/test_docs_links.py tests/sim/test_plans_index.py tests/sim/test_sitting_debrief_protocol.py tests/sim/test_runtime_records.py tests/sim/test_night_shift_gate.py -q -p no:cacheprovider`: 602 passed in 222.57 s.
- Verdict evidence: the launch logs under `~/.ros/log/2026-11-30-*` and the bags `~/Desktop/rosbags/2026-11-30_*`, with line numbers in `map/sheets/2026-11-30-robot.results.yaml`.
