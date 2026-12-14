---
id: BUG-229
kind: bug
title: 'A Ball arriving from the Platform''s -y side strikes the fixed pillar beside the Cup: turned Columns loses Ball 2 at its first Catch, and human lobs from that side miss 45 %'
status: inbox
created: '2026-12-14'
updated: '2026-12-14T15:51:56Z'
owners: []
priority: high
effort: m
hardware: robot
owner: hands
radius: subsystem
diagnosis: hypothesis
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-14-sitting-debrief.md
filed_by: claude
night_skip: sitting
night_skip_on: '2026-12-15'
night_skip_note: 'Its Sitting section is ready: measure the pillar, then fly turned Columns at 270 deg against 90 deg.'
---

At the Sitting of 2026-12-14 turned Columns ended MISSED_CATCH in 9 of 12 Attempts (5 of 5 at 90 deg). In 7 of them the Ball came down on its Site but lost vertical speed and was kicked 25 to 45 mm sideways, 100 to 150 mm above the Cup seat and about 70 mm off the Cup axis, always arriving from the Platform's -y side (bearing -60 to -128 deg) while the Cup was still sliding in from P2 at about 1.1 m/s. The owner watched it: a Platform strut hits the Ball.

The model agrees: `sim/model/meshes/platform.stl` has one fixed pillar on the -y side (x within 32 mm, y -125 to -51 mm, bearing -65 to -115 deg, a 64 x 61 mm shoulder then a 28 mm mast) and nothing like it at +y. The mesh is visual only in the sim, so no test sees it. Four of the seven killed Catches put the Ball directly over the pillar and a fifth grazes it.

Human lobs show the same: over 124 Catches in the bags of 2026-12-13 and 2026-12-14, Balls arriving at y below -20 mm missed 10 of 22 against 10 of 102 elsewhere. Part of the rim strikes of BUG-210 are probably this pillar.

Not a regression: the same end killed 4 of 5 Attempts at 90 deg on 2026-11-30. Reports: scratch `deb9/turned-diag.md` and `deb9/strut-collision.md` (summarised in logbook 2026-12-14-sitting-debrief).

## Sitting

- setup: level, armed, bb-fed
- why: the pillar's real position and height against the Cup are not measured, and flying the mirror angle is a direct test of the cause.
- do:
  - Before powering: measure the pillar on the Platform's -y side: its x and y from the Cup axis, its width, and its height above the Cup rim with the Hand at the top of its stroke and at rest. Say what the part is.
  - Fly `columns_turned` at 270 deg (the mirror of 90 deg, so the fed Site's Catches arrive from +y), 3 Attempts of 21 Throws, Sep. 125, Apex 0.95, Dwell 0.27.
  - Fly 3 Attempts at 90 deg with the same fields for comparison.
- pass: a data row. The debrief compares completed Attempts and first-Catch losses of Ball 2 at 270 deg against 90 deg.
- record: the pillar measurements; per Attempt the count caught and what the Ball hit.
- minutes: 15
