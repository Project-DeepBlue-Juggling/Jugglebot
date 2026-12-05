---
id: TKT-121
kind: ticket
title: 'BUG-173: after a Hand SPINOUT_DETECTED should the FAULT exit force a Homing, always, only past the clip, by the sheet rule only, or not at all?'
status: complete
created: '2026-12-03'
updated: '2026-12-02T21:26:32Z'
owners: []
priority: medium
effort: xs
hardware: none
owner: decision
radius: local
area: hand
blocked_by: []
links: []
parent: bug-a-hand-spinout-detected-leaves-the-hand-homed-so-nothing
type: question
---

At the Sitting of 2026-12-02 the Hand tripped SPINOUT_DETECTED four times after striking its top stop, and after the fourth the recovery skipped Homing because SPINOUT_DETECTED does not clear `is_homed`. Clearing it means a full seven-axis Homing, since `is_homed` is one flag for the robot.

## Options

1. A Hand SPINOUT_DETECTED counts as a reference loss (`reference_loss.py`, the BUG-122 path): `is_homed` is cleared and the FAULT exit homes. Legs unchanged.
2. As 1, but only when the Hand was past its 10.501 rev clip at the trip.
3. No code: the sheet and runbook tell the operator to home again after any Hand SPINOUT_DETECTED.
4. Leave it as it is.

## What each answer unblocks

1 or 2: the next night builds it with tests and holds it for a Sitting that confirms the FAULT exit homes, since it changes the recovery path. 3: a day Session edits the sheet rules (the night cannot edit `.claude/`). 4: the Item closes.

Recommendation: 1. One Homing is what the operator chose three times in four anyway, and it covers the case where the position reference is most in doubt.

## Answer

Agreed. Go with Option 1
