---
id: BUG-220
kind: bug
title: Columns end line says Empty start on every fed Attempt, Holding starts included
status: inbox
created: '2026-12-12'
updated: '2026-12-12T06:12:39Z'
owners: []
priority: low
hardware: none
diagnosis: confirmed
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-12-sitting-debrief-2.md
filed_by: claude
---

Sitting 2026-12-12: all four fed Columns Attempts were Holding starts, yet both early ends printed the suffix 'Empty start'. report.py prints it when the fed flag is true, and skill_node sets that flag for every Ball-Butler-fed goal. The notes of the Sitting read the wrong start kind from it. Fix: print the start actually flown.
