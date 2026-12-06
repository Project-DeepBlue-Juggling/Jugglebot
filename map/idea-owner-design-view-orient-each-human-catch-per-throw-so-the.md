---
id: IDEA-34
kind: idea
title: 'Owner design view: orient each human Catch per Throw so the Cup axis is colinear with the ball velocity at the Catch'
status: inbox
created: '2026-12-06'
updated: '2026-12-06T15:15:05Z'
owners: []
priority: medium
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-06-sitting-debrief-2.md
filed_by: claude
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

## Progress

- 2026-12-07: Unchanged. The learned human Catch landing correction on the held branch offline/fixes-2026-12-06-int (BUG-188) is a first learned element on the Catch side.
