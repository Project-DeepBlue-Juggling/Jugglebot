---
id: BUG-203
kind: bug
title: Columns ends on a missed Catch with the aim clamped at the 15 mm outward authority, Throws 50-104 mm outboard (BUG-78 class, still live)
status: complete
created: '2026-12-10'
updated: '2026-12-10T13:42:15Z'
owners: []
priority: medium
effort: xs
hardware: robot
owner: decision
radius: subsystem
diagnosis: hypothesis
area: skill-stack
blocked_by: []
links:
- bug-two-ball-columns-runs-end-on-a-missed-catch-of-ball-2-with
- logbook/2026-12-09-sitting-debrief-2.md
filed_by: claude
---

Found by the debrief of the Sitting of 2026-12-09 (quick sheet-less launch 23:12 on main, Ball Butler on).

Three of the four MISSED_CATCH ends (columns 94/95 at skill 96, columns_rotating 46/47 at skill 48 and 9/10 at skill 11) had the Catch aim clamped at the outward aim authority (15 mm; inward 35 mm) while the Hand Throw landed 50-104 mm outboard of its Site, so the Cup could not reach the ball. Two were Ball 1, one Ball 2. This is BUG-78's class (closed complete), still live. Separately, the Fit moved 25-50 mm in the last 0.5 s in two ends and the re-aim was refused (LIMIT_ACC, SECOND-WINDOW).

Any change to the outward authority is a limit change: owner decision. The cheaper lead is why the Hand Throws land 50-104 mm outboard (release error), which is on the Throw side.

## Progress

- 2026-12-10: Sitting 2026-12-10: a possible fourth instance (columns ended at 74 of 75 after a Throw landed 62 mm out in +x, the worst of the run and at the Cup's reach). Whether the aim sat at the 15 mm clamp is not in the log. The scatter fits the run's 20 mm sd per axis (expected max of 75 near 59 mm).
- 2026-12-10: Owner decision 2026-12-10: keep catch_outward_authority_mm at 15 mm and close. A 25 mm outward re-aim lifted Leg 1 off its Base joint on 2026-11-28, and the Throws in question landed 50 to 104 mm out, beyond any safe authority. The cause is Hand landing scatter; BUG-183 makes such an end clean. More reach would be mechanical or Sites closer together.
