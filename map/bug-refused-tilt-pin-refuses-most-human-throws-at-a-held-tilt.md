---
id: BUG-176
kind: bug
title: 'REFUSED_TILT_PIN refuses most human Throws at a held Tilt: the seed attitude is 0.06 to 0.09 deg off the receive attitude against a 0.057 deg tolerance'
status: in_progress
created: '2026-12-03'
updated: '2026-12-06T05:46:29Z'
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
filed_by: claude
night_skip: sitting
night_skip_on: '2026-12-06'
night_skip_note: Fixed on main 2026-12-03; On the 2026-12-06-robot Sitting sheet for its check (no REFUSED_TILT_PIN at a held Tilt).
---

Sitting of 2026-12-02, launch 3: in three tilted human_catch goals the Catch was refused REFUSED_TILT_PIN (seed attitude off the held receive attitude, unified_cycle.py near line 2583) on 7 of 10, 6 of 6 and 9 of 15 Throws, gap 0.061 to 0.087 deg over a 0.0573 deg (0.001 rad) tolerance. It began before the Leg 0 fault of that launch. This is why the owner saw no attempt to catch in the 8 deg goal (0 of 15). Why the seed gap varies per goal is not known.

## Sitting

- setup: level, armed
- why: The fix plans a tilted human Catch in the levelling frame that commanded its seed; offline the refusal reproduces at 0.077 deg and is gone with the fix. Only tilted goals on the robot show that every Throw within reach is now planned.
- do:
  - Only after BUG-174 has cleared Leg 0 for flight. Run the tilted human Throw goal of FEAT-74 at 4 degrees, started from the Active pose straight after Activate, and make about 6 lobs within reach.
  - Run it again at 8 degrees and catch at least two, so that return moves run between Catches.
- pass: no `TILT_PIN` refusal in either goal (the debrief greps the launch log), and every lob within reach is planned and flown.
- record: both result lines word for word, the number of lobs, and any lob the robot did not move for.
- minutes: 10

## Sitting result (2026-12-06 16:43)

- verdict: fail
- notes: (sheet 2026-12-06-robot-2, step 18) [derived: launch.log HUMAN-CATCH-REFUSED TILT_PIN: 4 deg goals 7 of 15 and 9 of 15, 8 deg goals 10 of 13 and 3 of 8 (29 refusals, nothing moved); seed gaps 0.126 to 0.239 deg against 0.0573 deg, each constant within a goal, all above the fix's 2e-3 rad frame-inherit bound.]

## Progress

- 2026-12-03: Fixed offline 2026-12-03: a Catch dispatched after its REST ended was re-keyed through the tilt map at the seed position, while the REST had commanded the attitude in its own frame (replay 0.0774 deg, live 0.077). A fixed-Tilt Catch now takes the record's frame (I-LEVEL-3). Waits on its Sitting check.
- 2026-12-06: Failed at the Sitting of 2026-12-06: TILT_PIN refused 29 of 53 tilted lobs (4 deg 7/15 and 9/15, 8 deg 10/13 and 3/8). The 2026-12-03 fix covers only frame differences under 2e-3 rad (FRAME_INHERIT_TOL); the gaps seen were 0.126 to 0.239 deg
- 2026-12-06: Owner approved the identity-test fix 2026-12-06: inherit the record frame unless a re-level or trim change happened, I-LEVEL-3 rewritten first; refused lobs stop counting toward the Throw cap (detail in the logbook)
