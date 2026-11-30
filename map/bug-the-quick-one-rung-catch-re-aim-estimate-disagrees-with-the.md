---
id: BUG-165
kind: bug
title: The quick one-rung Catch re-aim estimate disagrees with the full walk at the 5200 Leg acceleration default for Columns 0.80/100
status: inbox
created: '2026-11-29'
updated: '2026-11-29T03:57:08Z'
owners: []
priority: medium
hardware: none
blocked_by: []
links: []
parent: learner-generalisation
filed_by: claude
---

AIM_FULL_WALK = False (one rung, chosen at the 8000 limit) gives -0.288 where the full walk gives -0.302 for Columns Apex 0.80, Sep. 100 at the 5200 default. test_worst_rung_walk_equals_the_full_walk_on_the_probe_cases was moved to explicit 8000 limits, so it no longer covers the live default. Re-decide the walk or re-pin at 5200.
