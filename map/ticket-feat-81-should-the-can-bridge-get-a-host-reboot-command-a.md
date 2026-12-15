---
id: TKT-129
kind: ticket
title: 'FEAT-81: should the can-bridge get a host REBOOT command, a FORGET_DRIVES command, or stay reflashed at each bench swap?'
status: complete
created: '2026-12-15'
updated: '2026-12-14T22:19:50Z'
owners: []
priority: medium
effort: xs
hardware: none
owner: decision
radius: local
area: can-bridge
blocked_by: []
links: []
parent: feature-reboot-the-can-bridge-from-the-host-without-a-flash
type: question
---

After the bench Hand is swapped onto the Jugglebot bus port, the can-bridge still counts six silent Legs (it never forgets a drive it heard since boot), latches CAN_BUS_DOWN and refuses every Hand move; today only a reflash reboots it.

Options (detail in FEAT-81's `## Options (2026-12-15)`):

- A. A host REBOOT command, refused unless every drive is Idle or absent and nothing is Armed. Unblocks: a day Session builds it, then one bench check.
- B. A host FORGET_DRIVES command that clears the remembered drives under the same refusal. Unblocks: the same, with every reader of the flag reviewed.
- C. Keep reflashing at each bench swap. Unblocks: nothing to build; the Item is closed.

Recommendation: A, because a reboot returns every part of the firmware to the boot state it was written against. Both A and B touch firmware, so the Night Shift cannot build them; your answer sets what a day Session builds.

## Answer

Yes! Good thinking. I like option A.
