---
id: BUG-165
kind: bug
title: The quick one-rung Catch re-aim estimate disagrees with the full walk at the 5200 Leg acceleration default for Columns 0.80/100
status: inbox
created: '2026-11-29'
updated: '2026-11-30T16:02:14Z'
owners: []
priority: medium
effort: xs
hardware: none
owner: decision
radius: local
diagnosis: confirmed
area: skill-stack
blocked_by: []
links: []
parent: learner-generalisation
filed_by: claude
night_skip: input-decision
night_skip_on: '2026-12-01'
night_skip_note: Builds the answer you pick (re-pin at 5200 or AIM_FULL_WALK on) and merges if the gate says MERGE.
night_skip_input: 'TKT-116: keep the one-rung walk and re-pin its test at 5200, walk every rung, or re-probe the four cases first.'
---

AIM_FULL_WALK = False (one rung, chosen at the 8000 limit) gives -0.288 where the full walk gives -0.302 for Columns Apex 0.80, Sep. 100 at the 5200 default. test_worst_rung_walk_equals_the_full_walk_on_the_probe_cases was moved to explicit 8000 limits, so it no longer covers the live default. Re-decide the walk or re-pin at 5200.

## Options (2026-12-01)

1. Keep the one-rung walk and re-pin the test at the 5200 default with a 0.02 tolerance: the figure is display-only and both walks read below zero (-0.288 against -0.302). xs.
2. Walk every rung (`AIM_FULL_WALK = True`): the figure is exact again, at three times the solves (36 against 12, about 1.2 s instead of 0.39 s on an idle box).
3. Re-probe the four 2026-11-06 cases at 5200 first, then pick 1 or 2 on the numbers.

Recommendation: 1. The figure only feeds the display, the two walks agree on the sign, and option 2 triples a solve that runs on the box during a Sitting.
