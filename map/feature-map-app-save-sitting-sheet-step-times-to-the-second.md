---
id: FEAT-75
kind: feature
title: 'Map app: save Sitting sheet step times to the second'
status: inbox
created: '2026-12-01'
updated: '2026-11-30T14:14:39Z'
owners: []
priority: low
effort: xs
hardware: none
owner: none
radius: local
area: map-app
blocked_by: []
links:
- logbook/2026-11-30-sitting-times-hardening.md
filed_by: claude
---

The app stamps a step's saved_at to the minute (frontend/src/pages/NextSitting/today.ts returns HH:MM; server/app.py line 546 enforces ^\d{2}:\d{2}$). tools/sitting_times.py already reads HH:MM:SS with a 1 s slack, which turns most shared-minute step assignments into certain ones.

Change: today.ts returns HH:MM:SS and app.py accepts an optional seconds part. mapkit needs nothing.
