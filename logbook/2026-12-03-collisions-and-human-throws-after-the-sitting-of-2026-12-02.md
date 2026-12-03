---
title: "Bag analyses after the Sitting of 2026-12-02: mid-air contacts come from launch velocity scatter at the pass, about 0.35 m below the Apex; human lobs are lost because the Fit is 50 to 75 mm off, not the Cup; the Robot frame moved 146 mm and 10.6 deg during Columns"
type: investigation
date: 2026-12-03
status: complete
phase: "Sitting follow-up"
related_plan: learner-efficacy.md
related_issues: []
files_changed:
  - logbook/2026-12-03-collisions-and-human-throws-after-the-sitting-of-2026-12-02.md
  - logbook/INDEX.md
---

# Bag analyses after the Sitting of 2026-12-02

Read-only work on the three bags of 2026-12-02. No code changed.

## Summary

**Mid-air contacts in two-ball Columns (BUG-74, BUG-79).**
- A contact happens where the rising ball passes the falling one, about 0.35 m below the Apex, with
  the balls closing vertically at 5.5 m/s. It needs a sideways distance of 74 mm or less at that pass.
  Timing contributes nothing measurable.
- The pass separation has a core sd of 21 to 22 mm per axis. About two thirds of its variance is the
  falling ball's launch velocity error (27 mm/s sd, against a 15 mm/s floor for a self Throw). A third
  or more is the rising ball's release offset (sd 15 to 16 mm): the Hand releases from where it caught.
- The launch error is white: no share between Attempts, no trend with Throw index. About 40 % of it
  follows the Platform's measured velocity at release (r 0.58 along the line of the Sites).
- Core contact rate per pass: 0.53 % at Sep. 125, 0.13 % at 135, 0.009 % at 150. The measured rate
  at 125 is 1.0 to 2.1 %, which includes a tail of wild Throws.
- A different Apex for Ball 2 cannot remove the pass.

**Human Throws aimed and not kept (IDEA-16, IDEA-32, BUG-84).**
- In the 6 aimed and lost Catches the Cup was within about 9 mm of its aim; the ball crossed the rim
  plane 54 to 76 mm from the Cup centre. The Fit behind the last aim was 49 to 74 mm off.
- Human lobs are not clean parabolas: a parabola fitted to the early flight misses the crossing by a
  median 51 mm and horizontal speed falls about 7 % over the flight. Drag explains at most 5 mm.
- Only the true miss separates kept from lost: all 4 under 35 mm were kept, 4 of 17 between 35 and
  80 mm. Closing speed, descent angle, timing and Platform motion overlap.
- Fits made under 0.3 s before landing were right to 10 to 28 mm, but the re-aim was declined.
- The Platform's tilt changed by less than 1 deg in both Banking arms, so IDEA-32 compared two flat
  Cups.
- At both Hand jams the ball passed outside the rim with a marker under the Hand for over a second.

**The Robot frame moved (BUG-179).** The launch log's `Robot frame MOVED` lines step the origin from
x -91 to x -237 mm and the yaw from -37.2 to -47.9 deg across the two Columns launches, always the
same way. Either the base creeps on the floor during Columns or the base marker fit drifts.

**A correction to the debrief's scan.** Mocap often labels the ball's marker as a marker of another
body, so the debrief's scan of unlabelled markers missed contacts (launch 2 Attempt 14 has a pass at
63 mm). The Tracker is not affected.

## Discussion

**The unsettled-ball hypothesis is withdrawn for collisions.** The Catch offset in the Cup frame does
not predict the next Throw's lateral launch velocity (|r| 0.10; partial r -0.08 and 0.00). BUG-74's
"tail of lateral scatter" is confirmed and now has its parts. BUG-79's lean toward the partner Site
is confirmed for the velocity half and is asymmetric: 36 mm/s at the -62.5 mm Site against 13 mm/s
at +62.5, with the Platform still moving 91 mm/s beyond its command at release. The learner absorbs
the mean and adds 3 % or less of the variance.

**Why Sep. 150 and not an Apex offset.** Both balls must pass each other whatever their Apexes, so an
Apex difference only moves the pass. Separation acts on the tail directly. The risk is that scatter
grows with Separation because the Platform travels further; BUG-74's Sitting section flies it after
a rehearsal.

**Owner decisions, listed and not made.**
- Columns: release at the ball's own Site (estimated 0.12 % per pass), cut the Platform's motion at
  release (0.16 %), both (0.01 %). Both need code.
- Human Throws: a second re-aim at 0.2 to 0.35 s before landing (the minimum lead is 0.49 s today);
  a flight-bending term in the Fit; `landing_drag_k` at 0.055 (aims inside 35 mm go from 4 to 8 of
  21 on this data); a wider or funnelled Cup mouth.

## Verification

- 2026-12-03, `grep -c 'Robot frame MOVED'` on the three launch logs of the evening: 15, 23 and 0;
  first and last lines read as quoted above.
- 2026-12-03, `pytest tests/sim -q -k "logbook or docs_links or legacy or avoid or rated or mapkit"`:
  748 passed, 44 skipped.
