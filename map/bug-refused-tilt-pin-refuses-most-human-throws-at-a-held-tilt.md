---
id: BUG-176
kind: bug
title: 'REFUSED_TILT_PIN refuses most human Throws at a held Tilt: the seed attitude is 0.06 to 0.09 deg off the receive attitude against a 0.057 deg tolerance'
status: complete
created: '2026-12-03'
updated: '2026-12-09T23:41:21Z'
owners: []
priority: high
effort: m
hardware: robot
owner: hands
radius: subsystem
diagnosis: confirmed
area: skill-stack
blocked_by: []
links:
- map/feature-a-cup-solver-in-the-tilted-frame-so-a-human-throw-can-be.md
- logbook/2026-12-03-tilt-pin-seed-mismatch.md
- logbook/2026-12-06-sitting-debrief-2.md
- logbook/2026-12-06-tilt-pin-frame-identity.md
- logbook/2026-12-10-hop-branch-lands.md
filed_by: claude
---

Sitting of 2026-12-02, launch 3: in three tilted human_catch goals the Catch was refused REFUSED_TILT_PIN (seed attitude off the held receive attitude, unified_cycle.py near line 2583) on 7 of 10, 6 of 6 and 9 of 15 Throws, gap 0.061 to 0.087 deg over a 0.0573 deg (0.001 rad) tolerance. It began before the Leg 0 fault of that launch. This is why the owner saw no attempt to catch in the 8 deg goal (0 of 15). Why the seed gap varies per goal is not known.

## Sitting

- setup: level, armed
- branch: offline/fixes-2026-12-06-int
- why: the fix now keeps the record's frame unless a re-level or a trim change happened (I-LEVEL-3), and a refused lob is re-seated by a REST; the 2026-12-06 Sitting still refused 29 of 53 tilted lobs, so only tilted goals with Catches far from the wait Site show that every lob within reach is planned.
- do:
  - Build as in BUG-184's section: `colcon build --packages-select jugglebot_interfaces jugglebot`; a `REST_FRAME_NOT_ON_WIRE` line means the interfaces build was skipped.
  - Fly with FEAT-74 and IDEA-16, which failed on the same refusals: run the tilted human Throw goal of FEAT-74 at 4 degrees, started from the Active pose straight after Activate, about 6 lobs within reach, with Catches that end far from the wait Site (100 mm or more), then later lobs.
  - Run it again at 8 degrees and catch at least two, so that return moves run between Catches.
  - At the first Catch after each return REST, watch for no visible attitude step at the splice. After each goal `grep TILT_PIN launch.log`; if one appears, expect `HUMAN-CATCH-RESEAT-DUE`, then about 0.5 s after that lob's landing `HUMAN-CATCH-RESEAT in place at (x, y) mm` (a REST of at least 1.75 s, no translation), then `HUMAN-CATCH-WAITING`, and the next lob plans; exactly one re-seat per refusal.
  - Deliberate test, optional: change `level_trim_deg` while holding at a Tilt (the next held Catch is refused TILT_PIN by design) and watch the re-seat clear it.
- pass: no `TILT_PIN` refusal in either goal, or if one appears a HUMAN-CATCH-RESEAT sequence follows and the next lob plans; every lob within reach is planned and flown. The result line now ends `, R refused by the planner (nothing moved)`.
- record: both result lines word for word (with the refused count), the number of lobs, any lob the robot did not move for, every TILT_PIN and RESEAT line.
- minutes: 15

## Sitting result (2026-12-06 16:43)

- verdict: fail
- notes: (sheet 2026-12-06-robot-2, step 18) [derived: launch.log HUMAN-CATCH-REFUSED TILT_PIN: 4 deg goals 7 of 15 and 9 of 15, 8 deg goals 10 of 13 and 3 of 8 (29 refusals, nothing moved); seed gaps 0.126 to 0.239 deg against 0.0573 deg, each constant within a goal, all above the fix's 2e-3 rad frame-inherit bound.]

## Sitting result (2026-12-07 12:05)

- verdict: inconclusive
- notes: (sheet 2026-12-07-robot, step 19) [derived: step 19 not flown: the Sitting stopped at step 14 on core CAN bus Faults]

## Sitting result (2026-12-09 20:30)

- verdict: inconclusive
- notes (split into bullets):
  - (sheet 2026-12-09-robot, step 19) [derived: step 19 skipped, not flown (the 8 deg goal and its re-seat check were never flown). Step 17 and 18 4 deg goals in ~/.ros/log/2026-12-09-19-34-38-456411-jetson-932546/launch.log (lines 1702-3808): 0 TILT_PIN lines, 0 HUMAN-CATCH-RESEAT lines, 13 HUMAN-CATCH-REFUSED in the whole launch, all SETTLE_SITE (reach box, none TILT_PIN).
  - The criterion asks for both goals (4 and 8 deg) with Catches that end far from the wait Site; only 4 deg was flown, and its second goal stalled before the end.]

## Sitting result (2026-12-09)

- verdict: pass
- notes: (sheet 2026-12-09-robot-2, step 13) [derived: launch.log: 0 TILT_PIN, 0 HUMAN-CATCH-RESEAT lines in goals 3-5 (4 and 8 deg); refusals 2 per 15-lob tilted goal (SETTLE_SITE x3, LIMIT_JERK x1 at :4082 for a Landing 10 mm outside the reach box); result lines end ', 2 refused by the planner (nothing moved)' (:3729, :4636). 2026-12-06: 29 of 53 refused TILT_PIN.]

## Progress

- 2026-12-03: Fixed offline 2026-12-03: a Catch dispatched after its REST ended was re-keyed through the tilt map at the seed position, while the REST had commanded the attitude in its own frame (replay 0.0774 deg, live 0.077). A fixed-Tilt Catch now takes the record's frame (I-LEVEL-3). Waits on its Sitting check.
- 2026-12-06: Failed at the Sitting of 2026-12-06: TILT_PIN refused 29 of 53 tilted lobs (4 deg 7/15 and 9/15, 8 deg 10/13 and 3/8). The 2026-12-03 fix covers only frame differences under 2e-3 rad (FRAME_INHERIT_TOL); the gaps seen were 0.126 to 0.239 deg
- 2026-12-06: Owner approved the identity-test fix 2026-12-06: inherit the record frame unless a re-level or trim change happened, I-LEVEL-3 rewritten first; refused lobs stop counting toward the Throw cap (detail in the logbook)
- 2026-12-07: Frame-identity fix built and gated on the held branch offline/fixes-2026-12-06-int; awaits a robot Sitting (entry logbook/2026-12-06-tilt-pin-frame-identity.md), with a re-seat REST if a TILT_PIN still appears. Fly with FEAT-74 and IDEA-16, which failed on the same refusals.
- 2026-12-07: Sitting section updated 2026-12-07: far-Catch lobs required, re-seat lines named, flown with FEAT-74 and IDEA-16 (detail above).
- 2026-12-07: Not flown at the Sitting of 2026-12-07 (stopped at step 14 of 28 on the core CAN bus fault, BUG-193); verdict inconclusive. No TILT_PIN refusal in the 17 human lobs of the level goals.
- 2026-12-09: Flown at the Sitting of 2026-12-09, verdict unresolved: the 8 deg goal was skipped. The 4 deg goals (22 lobs) had 0 TILT_PIN and 0 RESEAT lines; all 13 refusals were SETTLE_SITE (Fit Landings well outside the reach box).
- 2026-12-10: Passed at the Sitting of 2026-12-09 (sheet 2, step 13): 0 TILT_PIN refusals in 34 lobs at 4 and 8 deg (29 of 53 on 2026-12-06). Lands with offline/fixes-2026-12-07-hop, still held.
- 2026-12-10: Landed on main 2026-12-10 with offline/hc-land-2026-12-10 (the Hop branch plus BUG-205 and the owner's human Catch defaults), after its Sitting pass; --full gate PASS.
