---
id: IDEA-34
kind: idea
title: 'Owner design view: orient each human Catch per Throw so the Cup axis is colinear with the ball velocity at the Catch'
status: in_progress
created: '2026-12-06'
updated: '2026-12-09T23:28:33Z'
owners: []
priority: medium
effort: l
hardware: robot
owner: decision
radius: subsystem
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-06-sitting-debrief-2.md
filed_by: claude
night_skip: waiting-trigger
night_skip_on: '2026-12-07'
night_skip_note: 'Feasibility noted 2026-12-07 (effort l): builds on FEAT-74 and BUG-176, which fly first; the Cup-axis residual read is the offline first step.'
---

The owner's design view for how a Catch should be oriented, from the Sitting of 2026-12-06. It is a direction for the Catch planner, not a gate or a fix.

## The view
- Compute the Catch orientation per Throw, so the Cup axis is colinear with the ball's velocity at the Catch, instead of a fixed Tilt angle.
- For three-ball robot and human juggling the Platform should probably still stay tilted between Catches and Throws, but that held attitude should fall out of moving from the Catch pose to the Throw pose, not out of an enforced magic number.
- On today's evidence the owner prefers a 4 deg Tilt to Level.

## The owner's step 18 note, verbatim
> "Overall, it seems pretty clear to me that tilting into the catch is the right approach, but I don't think we should force a certain angle here. I think the orientation for each catch should be calculated on the fly for each throw, so that each catch is perfectly colinear with the ball's velocity at the moment of the catch.

> Then, (for three-ball robot/human juggling) the Platform should probably still remain tilted between the catches and throws, but this 'resting'/'dwell' orientation should come out as a result of moving from the catch pose to the throw pose, NOT as a result of some enforced 'magic number'."

## Context
- Human Catch arrival angles at the Fit were 5.6 to 13.0 deg off vertical, so a fixed 4 or 8 deg Tilt toward azimuth 36 is within a few degrees of the arrival on average; the log has no Cup-axis residual to say how much a per-Throw angle would gain.
- Related: FEAT-74 (the tilted-frame Cup solver), IDEA-16, BUG-176.

Evidence: `logbook/2026-12-06-sitting-debrief-2.md`.

## Feasibility (2026-12-07)

- **What it would take.**
  - Take the Catch attitude per Throw from the Fit's velocity at the Catch plane, instead of the held Tilt.
  - Let the CATCH window slew to that attitude, where today a fixed-Tilt CATCH is planned as a held-attitude window (I-LEVEL-3, `fixed_tilt`).
  - Let the rest attitude between Catch and Throw follow from the Catch-to-Throw move, not a set Tilt.
  - This builds on the tilted-frame Cup solver (FEAT-74) and the frame-identity fix (BUG-176), both on the held branch `offline/fixes-2026-12-06-int` and not yet flown. I-LEVEL-3 would need rewording first.
- **Effort.** l: planner and invariant work, then a Sitting.
- **Hardware.** robot.
- **One risk.**
  - The Fit settles late. Re-aims arrived 0.31 to 0.46 s before the Catch against `human_catch_reaim_min_lead_s` 0.49 on 2026-12-06.
  - So a per-Throw attitude must come from an early Fit, or it adds a late attitude slew, and more Leg jerk, to a window that is already short.
- **Offline first step (s).**
  - Read the Cup-axis residual the Context says is missing: the angle between the held Cup axis and the Fit velocity at each 2026-12-06 Catch.
  - That gives the gain to expect before any planner work.

## Progress

- 2026-12-07: Unchanged. The learned human Catch landing correction on the held branch offline/fixes-2026-12-06-int (BUG-188) is a first learned element on the Catch side.
- 2026-12-10: Bag read of 2026-12-09 (launch 2): a Level human Catch commands Level (schedule.py passes receive_tilt=(0,0)), so the Cup axis misses the arrival by the full arrival angle, median 7.9 deg (4-10.5, 92 Throws). Held 8 deg left 1.5 deg and was the best goal (14/15). Rim strikes vs residual: p=0.55 Level, too few failures to tell.
- 2026-12-10: Built behind human_catch_colinear_cup (default off, held branch offline/idea34-colinear-cup); offline sweep: the per-Throw receive pin from a level wait plans 1 of 103 Throws of 2026-12-09 (LIMIT_JERK/HAND_LIMIT_C2/LIMIT_ACC) vs 93 held 8 deg, so not flyable as built; next design is an adaptive held Tilt
