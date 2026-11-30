---
id: BUG-166
kind: bug
title: Hand stop from the end of the grace window overruns the stroke clip at high Apex
status: inbox
created: '2026-11-29'
updated: '2026-11-29T09:14:36Z'
owners: []
priority: medium
effort: m
hardware: none
owner: decision
radius: subsystem
diagnosis: confirmed
area: firmware
blocked_by: []
links:
- plans/active/stream-delivery-contract.md
parent: stream-delivery-no-attempt-lost-to-a-host-delay
filed_by: claude
---

Found 2026-11-29 while measuring the stroke-clip margin of FW 54 stops (probe `hand_stall_stop.py --tentative` on the held branch `offline/stall-fw54-int`; Apex 0.95 to 1.42, clip 10.501 rev). It is not new in FW 54: it is at the exhaustion instants FW 53 already has.

A Hand C1 stop that starts at the end of the 14 ms C1 grace reaches 11.729 rev at Apex 1.42, which is 1.228 rev past the stroke clip. A C2 stop that starts at the end of the 20 ms grace at Apex 0.95 ends 0.106 rev below the floor. Stops that start between Knots stay inside the clip (C1 10.066 rev, C2 10.281 rev, floor +0.024 rev). The C1 grace has had no recorded margin above Apex 1.10 since it was raised to 14 ms.

Today the output clip limits what the drive is commanded, so the exposure is a stop that is cut short at the clip at speed. FW 54 makes exhaustion rarer (it moves from 70 ms to 170 ms after the stamp) but does not remove it. Options are noted in `canbridge_config.h` on the held branch: a grace that shrinks with speed, taking C1 whenever the C2 stop distance would pass the clip, or an Apex bound on the grace.
