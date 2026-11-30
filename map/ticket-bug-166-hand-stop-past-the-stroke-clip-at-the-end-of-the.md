---
id: TKT-117
kind: ticket
title: 'BUG-166: Hand stop past the stroke clip at the end of the grace: a speed-scaled grace, C1 when C2 would pass the clip, an Apex bound, or leave it?'
status: complete
created: '2026-12-01'
updated: '2026-11-30T21:28:56Z'
owners: []
priority: medium
effort: xs
hardware: none
owner: decision
radius: local
area: firmware
blocked_by: []
links: []
parent: bug-hand-stop-from-the-end-of-the-grace-window-overruns-the
type: question
---

BUG-166: a Hand stop that starts at the end of the C1 grace reaches 11.729 rev at Apex 1.42, 1.228 rev past the 10.501 rev stroke clip; a C2 stop from the end of its grace at Apex 0.95 ends 0.106 rev below the floor. It already exists in FW 53; FW 54 makes it rarer. The fix is firmware, so a day Session builds it.

## Options

1. A grace that shrinks with Hand speed.
2. Take C1 whenever the C2 stop distance would pass the clip.
3. An Apex bound on the grace (no margin measured above Apex 1.10).
4. Leave it: the output clip bounds the command.

## What each answer unblocks

1 to 3: a day Session builds it in the firmware, measured at the FEAT-73 bench. 4: the Item closes as accepted.

Recommendation: 1, measured at the FEAT-73 bench, because the overrun grows with speed and a speed-scaled grace closes both cases at once.

## Answer

I agree with your recommendation: go with Option 1
