---
id: PWAY-2
kind: pathway
title: Learner generalisation
status: complete
created: '2026-10-24'
updated: '2026-12-06T08:51:07Z'
owners:
- harrison
priority: medium
effort: xl
hardware: robot
owner: hands
radius: subsystem
area: learner
blocked_by: []
links:
- logbook/2026-12-06-learner-efficacy-archived-pway-2-closed.md
destination: Fewer Attempts are lost to Throw accuracy. The launch scatter is measured and traced to the release (about 15 mm/s per axis, accepted as the floor of this Hand), the Catch absorbs it, and the Learner on one Memory, with the plant model's lateral law fitted per release kind, keeps carried and Columns Throws from biasing each other, on top of the global plant model and online admissibility delivered 2026-11-06.
branch: main
---

Plan: `plans/archived/learner-efficacy.md` (written 2026-11-24 after the learner-efficacy review, archived 2026-12-06 when this Pathway closed).

Earlier plans: `plans/archived/learner-generalisation.md` (P3a, P3b, P3c, P1, P2 and P4 complete 2026-11-06; P5 retired and the plan archived 2026-11-24, its open items moved to `plans/archived/learner-efficacy.md`) and `plans/archived/box-sweep-same-site-fidelity.md` (archived 2026-11-06 as superseded: P3c retired the box).

The Destination was narrowed on 2026-11-24 (owner) to the scope of `plans/archived/learner-efficacy.md`. It used to promise that any Site, Apex, Dwell or yaw could be commanded and changed mid-Pattern; per-Site xy and a mid-Pattern change on the robot are no longer scheduled here.

The Destination was narrowed again on 2026-11-28 (owner). It no longer promises bias for new configurations or yaw, and carried Throws only as far as the per-release-kind plant model (BUG-138). Why: the launch scatter is a floor of this Hand (about 15 mm/s per axis, landing sd 14 to 17 mm), so those biases of 9 to 15 mm sit under it. The transit term (BUG-79), yaw (IDEA-12), the shrinkage estimator (FEAT-65) and the IMU study (IDEA-27) stay as Items.

## Outcome (2026-12-06, owner)

PWAY-2 delivered what a Learner can deliver. The accuracy outcome is bounded by this Hand's launch-scatter floor (about 15 mm/s per axis) and by the 15 mm outward Catch authority (the largest flown that held; 25 mm separated Leg 1). The Destination's first clause, "Fewer Attempts are lost to Throw accuracy", was **not demonstrated**. Clause by clause:

| Destination clause | Result |
| --- | --- |
| The launch scatter is measured and traced to the release | Done (E0, E1): about 15 mm/s per axis, a floor of this Hand |
| The Catch absorbs it | Partly: 15 mm outward is the largest authority flown that held (25 mm separated Leg 1; BUG-78, BUG-163) |
| The Learner on one Memory, lateral law per release kind | Built and flown on Columns; the carried (oval) side is verified offline; the oval on the shared Memory (IDEA-31) is unflown |
| Fewer Attempts are lost to Throw accuracy | Not demonstrated. The two Sittings of 2026-12-06 (28 Attempts and 571 Throws in the first; 27 Columns Attempts and 567 Throws in the second) lost about 5 Attempts per 100 Throws, to a lost ball in nearly every case (each debrief records two ABORTED_NO_RELEASE ends, BUG-183), against a mean run of about 22 Throws, about 4.5 per 100, in the endurance set of 2026-11-06 (a rough comparison, not like for like); the rate is not lower |

Loss-rate work is carried by BUG-74 (in progress), BUG-186 (inbox) and PWAY-8. BUG-79 moved to the two-ball-oval Pathway (the ring work); FEAT-65 and IDEA-31 are now parentless. Bounce-outs are not pursued and the residue of the old plan is dropped (logbook entry `2026-12-06-learner-efficacy-archived-pway-2-closed`).

## Progress

- 2026-12-06: Closed 2026-12-06 (owner): the Learner work is delivered; the accuracy outcome is bounded by this Hand launch-scatter floor and the 15 mm outward Catch authority, and fewer Attempts lost to Throw accuracy was not demonstrated (detail above).
