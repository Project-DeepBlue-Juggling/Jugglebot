---
id: BUG-186
kind: bug
title: The hop (first Throw of Ball 1) lands about 44 mm and 47 mm off every Attempt and writes no Memory row, so it never learns
status: complete
created: '2026-12-06'
updated: '2026-12-09T23:41:01Z'
owners: []
priority: high
effort: m
hardware: robot
owner: hands
radius: subsystem
diagnosis: confirmed
area: learner
blocked_by: []
links:
- logbook/2026-12-06-sitting-debrief-2.md
- logbook/2026-12-06-hop-learns-its-offset.md
- logbook/2026-12-10-hop-branch-lands.md
filed_by: claude
---

The hop (the first Throw of Ball 1 of every Attempt) lands on a fixed offset, scatter small, and writes no Memory row, so the Learner can never correct it. It is the dominant early killer of fed Columns.

## Measured (Sitting 2026-12-06 robot-2, 19 fed Columns Attempts)
- First-Throw mean offset (+44, -47) mm, scatter (16, 11) mm; every later Throw has mean (+0.3, -1.6) mm. Rotating Columns: (+25, -35) mm. The earlier Sitting of the day: (+24, -30) mm.
- With a first-Throw error of 70 mm or more, 6 of 10 Attempts were lost at Throw 1; under 70 mm, 0 of 10 (one-sided Fisher p 0.005).
- It lost 6 of 19 non-fault ends (32 %). Fixed Columns ends fell at 9.4 per 100 Throws in the first 8 Throws against 2.4 in the earlier Sitting.
- `HOP-COMMAND` is a model-only correction (`executor._hop_command`, queries `learner.model_command`, writes no row); its y part sits at the 30 mm clip in 13 of the first 17 Attempts.

## Wanted
- Owner approved (2026-12-06): let the hop write a Memory row in its own context so its offset is learned.

## Open owner question
The outward Catch authority is 15 mm against 35 mm inward. A +44 mm offset leaves about 29 mm after the clamp, which the Cup rim does not forgive; the clamp is the common mechanism in 9 of the 19 fed ends. Widen it for Throw 1 only, or leave it once the hop learns?

Evidence: `logbook/2026-12-06-sitting-debrief-2.md`. Related: BUG-178.

## Sitting

- setup: level, armed, bb-fed
- branch: offline/fixes-2026-12-06-int
- why: the Hop (first Throw of Ball 1) now writes a Memory row and learns its offset with a Hop-only lateral authority of 70 mm (owner decision); the first one or two Hops fly uncorrected, accepted. The baseline is a 64 mm first-Throw error (offset +44, -47 mm).
- do:
  - On the sheet, build once for the branch: `cd ros_ws && colcon build --packages-select jugglebot_interfaces jugglebot` (a new service field and a new message), start every node from one fresh launch, and after the Sitting rebuild from main if the branch is not landed.
  - Fly fed Columns for at least 8 Attempts (`ros2 action send_goal /jugglebot/juggle jugglebot_interfaces/action/Juggle "{pattern: columns, apex_m: 0.95, separation_mm: 125.0, dwell_s: 0.27, num_cycles: 21}" --feedback`), the same Pattern as the 2026-12-06 baseline.
  - After each Attempt read the Hop line: `grep "HOP-COMMAND" launch.log`. It reads `holding_start ... rows used N`, N counting up 0, 1, 2 toward 16; the first one reads `(identity -- no rows near)`.
  - Rotating Columns (goal as in BUG-184's section) has its own Memory and starts from zero; fly it afterwards only if time allows and note it separately.
- pass: the median first-Throw Landing error over Attempts 4 onward is under 35 mm (baseline 64 mm), and no Attempt is lost at Throw 1 with a first-Throw error under 70 mm.
- record: the HOP-COMMAND line per Attempt (rows used, correction dx and dy), the first-Throw error per Attempt, the end code per Attempt, any REJECTED or LIMIT_ refusal on skill 0 or the feed Catch.
- minutes: 25

## Sitting result (2026-12-07 12:05)

- verdict: pass
- notes (split into bullets):
  - (sheet 2026-12-07-robot, step 8) [derived: launch 1 log (~/.ros/log/2026-12-07-10-51-02-285943-jetson-2112622/launch.log) HOP-COMMAND lines 1333..12518: median first-Throw error 21.5 mm over Attempts 4 to 25 (first clause met); 5 Attempts (6, 8, 9, 11, 12) lost at Throw 1 with first-Throw error 19 to 42 mm, ends at lines 4600, 5409, 5706, 6378, 6690 (second clause violated).
  - Derived fail by the letter of the second clause; the owner flipped it to pass at the debrief (the Hop learned its offset; the Hop meeting Ball 2 is filed as its own Item)]

## Progress

- 2026-12-07: Fix built and gated on the held branch offline/fixes-2026-12-06-int; awaits a robot Sitting (entry logbook/2026-12-06-hop-learns-its-offset.md). Hop-only lateral authority 70 mm (owner); the first one or two Hops stay uncorrected, accepted.
- 2026-12-07: Open owner question: setting learner_lateral_authority_mm to 0 also turns the Hop's 70 mm off (it is the setting that skips the Mocap frame check). Owner wants to discuss.
- 2026-12-07: Passed at the Sitting of 2026-12-07 (owner flip from a derived fail): median first-Throw error 21.5 mm over Attempts 4 to 25 (baseline 64). The code is on the held branch offline/fixes-2026-12-06-int and lands with it. The 5 Hop plus Ball 2 double losses are BUG-198. (detail in logbook/2026-12-07-sitting-debrief.md)
- 2026-12-10: Landed on main 2026-12-10 with offline/hc-land-2026-12-10 (the Hop branch plus BUG-205 and the owner's human Catch defaults), after its Sitting pass; --full gate PASS.
