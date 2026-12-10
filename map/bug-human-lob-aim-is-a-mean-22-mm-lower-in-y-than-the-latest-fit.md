---
id: BUG-188
kind: bug
title: Human lob aim is a mean 22 mm lower in y than the latest Fit landing
status: complete
created: '2026-12-06'
updated: '2026-12-09T23:41:39Z'
owners: []
priority: medium
effort: m
hardware: robot
owner: hands
radius: subsystem
diagnosis: confirmed
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-06-sitting-debrief-2.md
- logbook/2026-12-06-learned-human-catch.md
- logbook/2026-12-10-hop-branch-lands.md
filed_by: claude
---

The owner saw at the robot that the Platform aims too far negative y for human lobs. The log confirms it in sign and size.

## Measured (Sitting 2026-12-06 robot-2, 35 flown lobs, refused and edge-clipped aims excluded)
- The committed aim sits a mean 22.1 mm (sd 15.0 mm) lower in y than the latest Fit landing, in 32 of 35 lobs. x has no offset (+1.4 mm, sd 19.9).
- Level +23.1 mm, Tilt +21.1 mm, so it is not a Tilt frame conversion. With no re-aim installed (the aim is the first Fit) it is +28.2 mm (sd 6.1).
- It does not correlate with the aim's x or y or with lead. Re-asks arrive at 0.31 to 0.46 s against the 0.49 s minimum and are declined, so they do not fix it.

## Open question
A +y aim bias constant, or a y term in the early-Fit extrapolation, is a model constant: not applied. First check in the bag (`tools/probes/human_catch_replay.py`) that the late Fit is the true crossing at the Cup height, and whether it is the unexplained horizontal acceleration of (124, 44) mm/s^2 measured on 2026-12-04. One thrower only, so a fixed-frame y and an along-heading offset cannot be told apart.

Evidence: `logbook/2026-12-06-sitting-debrief-2.md`.

## Sitting

- setup: level, armed
- branch: offline/fixes-2026-12-06-int
- why: the human Catch now records the true crossing of every human Throw and can learn a landing correction (six limits accepted by the owner as launch parameters; default record-only). Two blocks on the same lobs from the usual place show whether learning lowers the aim error.
- do:
  - Build as in BUG-184's section (the interfaces package changed). Optionally copy the seed first: `temp/learn/jugglebot/human_catch_v1.csv` (the runtime copy seeds from it on the first goal; `python tools/runtime_records.py status` says if a runtime copy exists).
  - Record-only block, defaults (`human_catch_learned_landing` false, `human_catch_learn_record` true): `ros2 param set /ball_tracker_node detect_human_throws true`, Activate, then `ros2 action send_goal /jugglebot/juggle jugglebot_interfaces/action/Juggle "{pattern: human_catch, num_cycles: 15}" --feedback`; lob from the usual place, Apex about 1.8 m or more, one Ball at a time.
  - At goal start `grep "HUMAN-CATCH-LAW record-only" launch.log` shows `correction=off ... record=on`; per Throw `grep HUMAN-CATCH-TRUTH launch.log` gives `err_aim=` and `|e|` of the uncorrected aim, `rows=+n/N` growing.
  - Learned block: `ros2 param set /skill_node human_catch_learned_landing true` then a NEW goal (read at goal accept), the same 15 lobs from the same place. At goal start the LAW line reads `correction=active`; per Throw `grep HUMAN-CATCH-LEARNED launch.log` (expect about 30 to 45 mm corrected at 0.57 s of lead).
  - Restore: `ros2 param set /skill_node human_catch_learned_landing false` and `ros2 param set /ball_tracker_node detect_human_throws false`.
  - Untested: lobs from the opposite side. If the owner wants to throw from a second place, fly 15 lobs from at least 90 deg around as a data step; its first five should be no worse than record-only.
- pass: the median HUMAN-CATCH-TRUTH aim error with learning on is below the record-only goal's, and Catches are at least the record-only goal's; no rise in SETTLE_SITE refusals; one TRUTH line per Throw, no `HUMAN-CATCH-ROWS-NOT-WRITTEN`, no `human Throw truth disabled`.
- record: both result lines word for word, lobs per goal, where you stood, the median and mean `|e|` per block, the LAW lines, start and end clock times, the bag directory.
- minutes: 25

## Sitting result (2026-12-07 12:05)

- verdict: inconclusive
- notes: (sheet 2026-12-07-robot, step 23) [derived: step 23 not flown: the Sitting stopped at step 14 on core CAN bus Faults]

## Sitting result (2026-12-09 20:30)

- verdict: inconclusive
- notes (split into bullets):
  - (sheet 2026-12-09-robot, step 23) [derived: step 23 skipped, not flown (the learned block was not flown).
  - Record-only data exist: HUMAN-CATCH-LAW lines ~/.ros/log/2026-12-09-18-58-43-338908-jetson-199488/launch.log 21208 rows=240, ~/.ros/log/2026-12-09-19-34-38-456411-jetson-932546/launch.log 470 rows=406, 1689 rows=829, 1972 rows=868 (record=on, correction=off); ~/.ros/log/2026-12-09-18-58-43-338908-jetson-199488/launch.log 14 HUMAN-CATCH-TRUTH lines,
  - ~/.ros/log/2026-12-09-19-34-38-456411-jetson-932546/launch.log 44; no ROWS-NOT-WRITTEN and no 'truth disabled' line in either launch. Median aim error with learning on was not measured.]

## Sitting result (2026-12-09)

- verdict: pass
- notes: (sheet 2026-12-09-robot-2, step 17) [derived: HUMAN-CATCH-TRUTH median aim error 23 mm (n=8) with learning on (goal 7) vs 54 mm (n=9) record-only goal 1, p=0.0007; Catches 7 vs 7 logged (12/15 vs 7/15 by the Cup sensor); SETTLE_SITE refusals 1 vs 2; 107 TRUTH lines for 107 lobs, 0 ROWS-NOT-WRITTEN, 0 truth disabled.]

## Progress

- 2026-12-07: Learned human Catch built and gated on the held branch offline/fixes-2026-12-06-int; awaits a robot Sitting (entry logbook/2026-12-06-learned-human-catch.md). Six limits accepted as launch parameters; default is record-only (human_catch_learned_landing false).
- 2026-12-07: Not flown at the Sitting of 2026-12-07 (stopped at step 14); verdict inconclusive. Record-only rows written: 240 data rows, all live, none before the goal started.
- 2026-12-09: Flown at the Sitting of 2026-12-09, verdict unresolved: the learned block (step 23) was skipped. Record-only rows grew 240 to 868 with no write failures; the aim error is biased -y (launch 1 mean y -42.6 mm, n=10; launch 2 x -31.7, y -18.1 mm, n=31).
- 2026-12-10: Owner adopted the correction ON by default 2026-12-10, on offline/hc-land-2026-12-10.
- 2026-12-09: Offline walk-forward replay of the branch's learner over 37 lobs of 2026-12-09: correction ON predicts a median aim error of about 33-38 mm against about 51 mm record-only (better in 26 of 37 lobs); the 60 mm cap does not bind; the per-lob scatter floor is about 33 mm. No code defect found.
- 2026-12-09: Risk: the law has no heading term, so steep-heading lobs (as late in launch 2) are over-corrected by about +15-20 mm in y; lobs from the opposite side are untested. The aim moves about 30 mm toward +y, so watch SETTLE_SITE refusals in the flight.
- 2026-12-10: Passed at the Sitting of 2026-12-09 (sheet 2, step 17): learned correction ON, median aim error 23 mm (n=8) against 54 mm record-only (p=0.0007); Cup-sensor Catches 12/15 against 7/15. Default still record-only; the owner decides the default. Lands with the hop branch, still held.
- 2026-12-10: Landed on main 2026-12-10 with offline/hc-land-2026-12-10 (the Hop branch plus BUG-205 and the owner's human Catch defaults), after its Sitting pass; --full gate PASS.
