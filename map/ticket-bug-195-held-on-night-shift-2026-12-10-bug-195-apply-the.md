---
id: TKT-127
kind: ticket
title: 'BUG-195 held on night-shift/2026-12-10-BUG-195: apply the audit''s 2 fixes and merge, apply one, merge as is, or drop?'
status: complete
created: '2026-12-10'
updated: '2026-12-09T22:49:13Z'
owners: []
priority: medium
effort: xs
hardware: none
owner: decision
radius: local
area: skill-stack
blocked_by: []
links: []
parent: bug-a-single-100-ms-bus-off-sample-forces-a-fault-and-a-stow-and
type: question
---

## Context

The Night Shift of 2026-12-10 built your option A (TKT-124, 5 s window) on `night-shift/2026-12-10-BUG-195`. A Fault visit that saw a fatal CAN error still stows at once, but stays in FAULT, and `clear_errors` is refused with a one-line notice, until `/link_status` has read the core bus OK with no `tecInc` growth for 5 s. The suite passed on the audited tip (log of 2026-12-10, exit 0). The audit left two behaviour findings open, so the gate held it.

## The two open findings

1. **The 5 s window is not anchored to the Fault.** It counts from the last bad `/link_status` sample. A BUS_OFF lasts about 1.4 ms, so the 10 Hz samples can miss it; if the bus read OK for 5 s before, the first `clear_errors` after the Stow is accepted at once, the 2026-12-07 re-arm case. Fix: restart the window when the Fault sees the fatal CAN error.
2. **Every `clear_errors` is refused for 5 s, not only the one that would leave FAULT.** A clear sent to clear an ODrive error, a Teensy Guard latch or to retry a failed Stow is dropped too. A failed Stow therefore cannot be retried for 5 s while the Platform may be held up. Fix: route the clear as today, and let only the exit out of FAULT wait for the window.

## Options

- **A. Apply both fixes and merge (recommended).** The next night makes both changes with tests, re-audits and merges on MERGE.
- **B. Apply fix 1 only.** Keep refusing every clear for 5 s.
- **C. Merge as is.**
- **D. Drop it.**

Recommendation: A. Fix 1 closes the case you chose option A for; fix 2 keeps a Stow retry possible on a stormy bus.

## Answer

Agreed. Go with Option 1
