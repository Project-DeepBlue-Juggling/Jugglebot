---
title: "Robot Sitting 2026-12-11 debrief: the axis-line rest takes the slide after a tilted human Catch from 34 mm to about 2 mm (BUG-207 passes, it becomes the default), the flat Level return shows no tilt change, the 10-of-15 gate passes again at 13 (IDEA-16), and Columns completes 100 of 100 for the first time. Leg 0 spun out again and needed a recalibration (BUG-174 reopened); Homing after the drive reboot looped with no reason shown (BUG-209)."
type: investigation
date: 2026-12-11
status: complete
phase: "Sitting debrief"
related_plan: human-partner-juggling.md
related_issues: [BUG-207, IDEA-16, BUG-187, BUG-174, BUG-209, BUG-210, BUG-211, BUG-5, BUG-178, BUG-179]
files_changed:
  - logbook/2026-12-11-sitting-debrief.md
  - logbook/INDEX.md
  - docs/project-map.md
  - docs/runbook.md
  - docs/sitting-times.csv
  - docs/records.md
  - map/sheets/2026-12-11-robot.results.yaml
---

# Robot Sitting 2026-12-11 debrief

## Summary

One launch on `main` (18:36 to 18:57, can-bridge v56), sheet `2026-12-11-robot`, all flown steps done. Seven human Catch goals (78 lobs, one goal cut short by a Leg 0 drive fault and flown again), then four off-sheet Ball-Butler-fed Columns Attempts.

| Item | Step | Derived | Measured |
|---|---|---|---|
| IDEA-16 | 7 | pass | 13 of 19 caught (15 planned, 4 refused); the gate is 10 |
| BUG-207 | 12 | pass (owner flipped a literal fail) | sideways travel after touch-down 34 mm with the rest at the Landing; 2.5, 1.9, 2.0 and 2.2 mm median with the axis rest at 8, 5, 10 deg and adaptive; one Catch of 32 at 5.4 mm against the 5 mm line |
| BUG-187 | 14 | inconclusive | no Hand jam and no wild release happened |

Nothing merged: no Item had a held branch. The owner decided that the axis-line rest becomes the default; BUG-207 closes when that change lands.

## Big picture

What went well. The axis-line rest does what it was built for: the second move after a tilted Catch is gone at every Tilt flown, and the owner heard clean Catches where the old rest was the jerkiest goal of the night. The flat Level return shows no tilt change in 15 returns. Columns completed 100 of 100, its first three-digit run, at the third try.

What did not. Leg 0 spun out for the fifth time, on a mild move, and this time a power cycle did not clear it: the Leg held at 20 A until the owner recalibrated it. The recovery then exposed two software defects in Homing after a drive reboot. Human Catches were 55 of 66 flown lobs, no better than last time.

What it means. The slide was a rest-placement problem and is fixed. The jerk the owner feels is the second move, not the peak at touch-down, which is unchanged. The owner's worry that the aim ignores the Tilt at 10 deg is refuted: the error does not grow with Tilt. Something else is one-sided: ten of eleven misses fell to the same side of the Cup, at Level too. Leg 0's fault is the encoder (lost counts or a slipped mount), not the loom, the motion or today's new code.

Next steps. BUG-207: land the default, close. BUG-174: the owner reads Leg 0's new index offset against the backup, which tells a slip from lost counts. BUG-209: the index-search fix and the missing reason are in hand; how to bound the loop is the owner's choice. BUG-210: an offline study of the two bags for the one-sided miss. IDEA-16: its section needs rewriting for the cascade stage. BUG-187 waits for an event.

## The human Catch goals

| Step | Goal | Result |
|---|---|---|
| 7 | Level, flat return | 13 of 19, 2 missed, 4 refused (3 SETTLE_SITE, 1 LIMIT_ACC on a corner aim) |
| 8 | 8 deg, rest at the Landing | 9 of 11, 1 missed, 1 refused |
| 9 | 8 deg, axis rest | 8 of 10, 2 missed |
| 10 | 5 deg, axis rest | ended on the Leg 0 fault at 1 of 2; flown again, 10 of 10 |
| 11 | 10 deg, axis rest | 7 of 10, 3 missed |
| 12 | adaptive from 8 deg, axis rest | 7 of 11, 3 missed, 1 refused |

Sideways travel is the commanded Platform's displacement between 0.15 and 0.8 s after touch-down (forward kinematics of `/leg_cmd_executed`). The 2026-12-10 "hump" definition over-counts once the slide is gone, because it then finds the run-out of the main move. Four `HUMAN-CATCH-AXIS-REST-FALLBACK` lines were logged, at DEBUG, so the operator's console never showed them; the 12.5 mm Catch in step 12 (lob 239) was one of them and does not count.

Peak jerk in the 0.5 s after touch-down is not lower with the axis rest (106 to 152 k mm/s3 median against 144 k in step 8, 50 k at Level). The axis rest removes the second move; it does not change the main move.

Level return: peak angular acceleration 0.05 deg/s2 and no tilt change in 15 returns. The same method on the 2026-12-10 Level goal gives 1.0 deg of tilt change per return.

Misses (11): seven rim strikes or edge cases (51 to 79 mm from the Cup centre; capture needs under 72), four aim misses (157 to 207 mm), no bounce-out. Ten of the eleven had the Ball toward azimuth 126 deg, across the Tilt direction. Fit error at plan time is 54 mm median for misses and 58 mm for Catches, so it does not separate them. Filed as BUG-210.

## Leg 0 SPINOUT and the recovery (BUG-174, BUG-209)

At 18:44:05.975 Leg 0 disarmed with SPINOUT_DETECTED during step 10. In one 10 ms sample of `/robot_state` its position estimate stepped 31 mrev and the velocity estimate read 13.8 rev/s, with the measured current at 0.1 A and the other five Legs unmoved. The current then followed the false estimate to 20 A and the drive disarmed 40 ms later. The Catch in progress was planned at 40 % of the velocity limit and 63 % of the acceleration limit, below the 22nd percentile of 421 Catch moves; that lob used the fallback rest, not the axis rest. `can3_errors` stayed at zero and the bus at 45.3 V.

After the power cycle the commutation was still wrong by about 80 electrical degrees: on the re-activate Leg 0 held at 20 A where Leg 1 needed 1.8 to 3.2 A. The owner's recalibration from the ODrive GUI cleared it.

Then, from 18:46:19 to 18:47:01, the orchestrator went HOMING, FAULT, BOOT, HOMING about twelve times with "no robot_state.error[] strings". Two defects: the bridge node clears the homed flag on a drive reboot but not its encoder-search-done state, so Homing skipped the index search; and a failed Homing retries without limit while its reason is dropped.

## The Columns Attempts (off-sheet)

| Clock | Result |
|---|---|
| 18:54:00 | 40 of 41, MISSED_CATCH: a Throw 134 to 144 mm wide with a normal Hand stroke (BUG-211) |
| 18:54:58 | 10 of 11, MISSED_CATCH: the Platform sat 52 mm from the Fit's Landing; aim shortfall or rim strike, not told apart |
| 18:55:26 | 1 of 2, LIMIT_ACC at the CATCH: Leg 2 at +0.100 s, 5243 against 5200 mm/s2, refused at install (BUG-5, third such end) |
| 18:55:51 | 100 of 100, completed in 62 s. Landing median 27 mm, worst 54. A Holding start. |

The 100-Catch run had five bridge stalls of 35 to 44 ms and two emitter gaps of 47 ms, no STOP, no lane message and no Hand stall.

## Discussion

Three beliefs changed.

The Leg 0 SPINOUT was recorded as resolved in the session notes. It is not: this is the fifth event, and the 2026-08-15 and 2026-12-02 signature (the estimate jumps while the Leg is still) is confirmed. What is new is that the error survived a power cycle, which points at the encoder's index or mount and away from a transient.

The owner suspected at step 11 that the Platform does not account for its Tilt when it moves under the Ball. The test was the Cup-minus-Ball error along the Tilt direction against sin(Tilt): a lever of 145 to 200 mm would give a positive slope of that size. The measured slope is -66 (±33) mm for caught lobs, and the commanded Platform overshoots its rest by at most 5 mm at 10 deg. The hypothesis is withdrawn. The lob that struck the Platform structure cannot be identified from the Ball tracks.

BUG-207's criterion asked for every Catch under 5 mm. One of 32 measured 5.4 mm. The literal verdict was a fail; the owner flipped it, on the grounds that the median fell from 34 mm to about 2 mm and no jerk was heard. The criterion was written before the measure existed, and 5 mm was a guess at "gone".

The expected 2 cm shift of the Cup's rest away from the thrower could not be measured to better than about 20 mm: the direction is right, the size is not established.

## Correction, same day (the offline study for BUG-210)

Two statements above are withdrawn. The study fitted each missed Ball's free flight before contact and extended it to the Cup plane, over both Sittings (136 lobs, 17 misses).

- There were no aim misses. The four "aim misses" of 157 to 207 mm were positions after a rebound. In free flight every one of the 17 misses arrived 40 to 89 mm from the Cup seat: all are rim or edge events.
- The misses are not one-sided. Against the fitted capture centre, the 2026-12-11 misses sit about 36 mm to one side and the 2026-12-10 misses about 41 mm to the opposite side. The "+126 deg" reading came partly from the rebounds and partly from a 19 mm error in the Cup seat constant the probe uses.

What separates a miss from a Catch is the scatter of the Fit at plan time: its distance from its own mean is 29 mm median for Catches and 56 mm for misses. The Fit's bias (about 56 mm) is the same for both and the learned correction removes most of it. Platform tracking, clamps and timing are each under 13 mm. No small change is expected to gain a Catch; one Sitting cannot detect a gain of 1 in 66 (the miss count varies by about 2.7).

BUG-210 is closed on this. The seat constant is filed separately: it affects the probe and the trapped-Ball scan, not the Catches.

## Follow-ups filed

- BUG-209: Homing after a drive reboot skips the index search and loops with no reason shown.
- BUG-210: human Catch misses fall to one side of the Cup.
- BUG-211: one Columns Throw 134 to 144 mm wide with a normal Hand stroke.
- BUG-174 reopened. Owner decisions listed there and not made: a current check at Activate (one Leg above three times the median of the other five and above 8 A for 0.5 s at rest), and a required index search after any Leg SPINOUT.

## Estimates

```
Pattern                sheets  attempts   flying min   median min/Att
columns                    13       269         87.7             0.77
human_catch                 8        48         67.8             1.98
```

The sheet's estimate was 16 min data-based beside 51 min hand-written; the launch ran 21 min, about 5 of them in the Leg 0 recovery.

## Verification

- Derived verdicts: `python -m mapkit sheet derive`, `confirm --changed BUG-207` and `close` on `2026-12-11-robot` (2026-12-11), wrote 3 Sitting results.
- Trapped-Ball scan: `python tools/trapped_ball_finder.py ~/Desktop/rosbags/2026-12-11_18-36-50` (2026-12-11), sections (b) and (c) "none".
- The bag phantom replay for IDEA-16 was not run; the check used instead is in the Item's Sitting result.
- Tests: see the commit message for the (date, command, result) triple.
