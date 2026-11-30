---
id: TKT-116
kind: ticket
title: 'BUG-165: keep the one-rung re-aim walk and re-pin its test at 5200, walk every rung, or re-probe first?'
status: complete
created: '2026-12-01'
updated: '2026-11-30T21:34:31Z'
owners: []
priority: medium
effort: xs
hardware: none
owner: decision
radius: local
area: skill-stack
blocked_by: []
links: []
parent: bug-the-quick-one-rung-catch-re-aim-estimate-disagrees-with-the
type: question
---

BUG-165: the one-rung Catch re-aim figure reads -0.288 where the full walk reads -0.302 for Columns 0.80/100 at the 5200 Leg acceleration default, and the test that justified the one-rung walk now runs at 8000 only. The figure is display-only and both readings are below zero.

## Options

1. Keep the one-rung walk; re-pin the test at 5200 with a 0.02 tolerance. The night builds it and merges on MERGE.
2. Walk every rung: exact figure, three times the solves (about 1.2 s against 0.39 s idle).
3. Re-probe the four 2026-11-06 cases at 5200 first, then decide.

## What each answer unblocks

1 or 2: a night unit and a merge on MERGE. 3: a night probe and a follow-up question with the numbers.

Recommendation: 1, because the figure is display-only and option 2 triples a solve that runs during a Sitting.

## Answer

I agree with your recommendation: go with Option 1
