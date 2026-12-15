---
id: BUG-223
kind: bug
title: A Splice inside a Tilt slew computes a seam Hand rate up to 0.021 rev/s off the spline
status: in_progress
created: '2026-12-12'
updated: '2026-12-15T16:22:18Z'
owners:
- night-shift
priority: low
effort: s
hardware: robot
owner: none
radius: subsystem
diagnosis: confirmed
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-12-sitting-debrief-2.md
filed_by: claude
---

Found porting BUG-146 (2026-12-12): _seam_velocity uses a 3-Knot window and differs from the clamped spline by up to 0.021 rev/s in a Tilt slew, so a re-aim or handoff Splice there can still be refused HAND_LIMIT_C2 at the seam. Fail-closed and no worse than main. The fix touches I-PLAN-11, so it needs its own unit.

## Night Shift 2026-12-15

- Fixed on the held branch: `_seam_velocity` now gives the seam Knot the Hand rate that is smooth against the two Knots the joined plan carries (the head's `k_s-1` and the Segment's Knot 1), which is what `validate_cycle` checks at `k_s`. Pose and tilt rates are unchanged bit for bit; a level series, a pure `extend` and a release seam keep the old rate. INVARIANTS.md is not touched.
- Offline (level REST spliced at every Knot of aimed Throws at 7, 9 and 11 deg): the 7 Splices main refused HAND_LIMIT_C2 are accepted, the seam step falls from up to 3.39 rev/s^2 to below 1e-10. It changes the streamed Hand rate at a tilted Splice seam by about 0.01 rev/s or less, and lets those Splices fly, so it needs a Sitting.

## Sitting

- setup: level, armed
- why: the seam Hand rate is streamed to the Hand, and only flight shows the accepted tilted Splices run without a Hand fault.
- do:
  - Fly the stand-still human exchange (aimed Throw back, release Tilt about 8.6 deg) as on 2026-12-13, 2 goals of 10 lobs.
- pass: no Splice refused HAND_LIMIT_C2 at its seam, and no Hand Guard or drive fault in the goals.
- record: Splices accepted and refused with their codes; any Hand fault line.
- minutes: 15
- branch: night-shift/2026-12-15-BUG-223

## Progress

- 2026-12-15: Night Shift 2026-12-15: held on night-shift/2026-12-15-BUG-223: (b) 1 audit finding open (exemption tests), (c) robot; unblocked by your call in its ticket and a Sitting pass
- 2026-12-16: Night Shift 2026-12-16: resumed per TKT-132 (A), exemption tests added on night-shift/2026-12-15-BUG-223, suite green, held only at (c); unblocked by a Sitting pass, then /sitting-debrief merges
