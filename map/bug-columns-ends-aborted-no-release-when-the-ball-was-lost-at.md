---
id: BUG-230
kind: bug
title: 'Columns ends ABORTED_NO_RELEASE when the Ball was lost at the Catch before: the Catch verdict abstains on SEATED samples left by the previous Ball'
status: in_progress
created: '2026-12-14'
updated: '2026-12-14T18:42:51Z'
owners:
- night-shift
priority: medium
effort: s
hardware: robot
owner: none
radius: subsystem
diagnosis: confirmed
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-14-sitting-debrief.md
filed_by: claude
---

At the Sitting of 2026-12-14 two fed Columns Attempts ended `ABORTED_NO_RELEASE` ("throw 21/21 never left the hand", "throw 32/40 never left the hand"; launch log lines 389 and 683).

Neither was a stuck Ball: the Ball had been lost at the Catch before (throw 19 landed (+91, -115) mm off, throw 28 landed (-216, +44) mm off after a mid-air collision). The Catch verdict abstained on SEATED samples left in the Cup history by the previous Ball, so the schedule asked an empty Cup to throw.

The end should read MISSED_CATCH with the lost Ball named. Same family as the liveness work of I-CATCH-10 (BUG-183, BUG-204) and the wording of BUG-187. Evidence: scratch `deb9/turned-diag.md`, last section.

## Night Shift 2026-12-15

- Confirmed for the second end (throw 32/40): two lost Catches each abstained on SEATED samples 0.007 to 0.018 s after their window opened, the previous Ball still reading SEATED about 0.107 s after its release. Fixed on the held branch: on a release-anchored window a SEATED sample votes only from 0.10 s before the Landing (`CAUGHT_LEAD_S`); liveness is still judged over the whole window.
- Not fixed, a different mechanism: the first end (throw 21/21). Ball 1 was lost at skill 20, the Catch that carries the Stop, and that Catch never arms a verdict by design (`shadow_landing`). Arming it is a design choice, not a sample rule.
- The fix edits I-CATCH-8 in INVARIANTS.md, so a day Session merges it after a Sitting.

## Sitting

- setup: level, armed, bb-fed
- why: the change decides when a lost Catch ends the Attempt, and only a real lost Ball shows that a true Catch is never read as a miss.
- do:
  - Fly fed Columns as on 2026-12-14 (Sep. 125, Apex 0.95, Dwell 0.27) for at least 4 Attempts of 21 Throws; no deliberate miss is needed.
- pass: every Catch the operator saw made is booked caught (no MISSED_CATCH on a held Ball), and any Ball lost at a Catch ends MISSED_CATCH naming it, not ABORTED_NO_RELEASE.
- record: per Attempt the end line; every CATCH-EVIDENCE-EARLY-SEATED line and whether the operator saw that Catch made.
- minutes: 20
- branch: night-shift/2026-12-15-BUG-230

## Progress

- 2026-12-15: Night Shift 2026-12-15: held on night-shift/2026-12-15-BUG-230: (b) 2 audit findings open, (c) robot, (f) INVARIANTS.md I-CATCH-8; unblocked by a Sitting pass, then a day Session merges it
