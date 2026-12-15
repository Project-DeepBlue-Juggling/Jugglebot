---
id: TKT-130
kind: ticket
title: 'BUG-213: should a stuck Activate be ended by a firmware ACTIVATE_ABORT from the host, by a firmware-side current check, by a host Soft E-stop, or left to its 10 s timeout?'
status: complete
created: '2026-12-15'
updated: '2026-12-14T22:21:23Z'
owners: []
priority: medium
effort: xs
hardware: none
owner: decision
radius: local
area: can-bridge
blocked_by: []
links: []
parent: bug-the-host-cannot-abort-the-firmware-activate-ladder-a-leg
type: question
---

A Leg with a wrong commutation reference sits at its 20 A cap for the whole 10 s Activate ladder, because only the firmware can end the ladder; the host's current check names the fault after about 2 s but has no lever.

Options (detail in BUG-213's `## Options (2026-12-15)`):

- A. A firmware ACTIVATE_ABORT command the host check sends at its trip. Unblocks: a day Session builds it, then a bench Leg check.
- B. The firmware runs the same current check inside its own ladder. Unblocks: the same, with the thresholds in firmware.
- C. A host RPC that raises the Soft E-stop. Unblocks: the same; it is a wider lever.
- D. Leave it. Unblocks: the Item is closed.

Recommendation: B, because the firmware is the Leg path's safety authority and the host check was blind at the 2026-12-12 Sitting. Every option but D is firmware, built in a day Session.

## Answer

Agreed. Go with B.
