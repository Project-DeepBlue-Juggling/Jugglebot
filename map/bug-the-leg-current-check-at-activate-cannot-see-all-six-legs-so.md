---
id: BUG-216
kind: bug
title: The Leg current check at Activate cannot see all six Legs, so it can never trip
status: complete
created: '2026-12-12'
updated: '2026-12-12T07:08:22Z'
owners: []
priority: high
effort: s
hardware: none
owner: none
radius: local
diagnosis: confirmed
area: can-bridge
blocked_by: []
links:
- logbook/2026-12-12-sitting-debrief-2.md
- logbook/2026-12-12-activate-current-check-could-not-see.md
filed_by: claude
---

Sitting 2026-12-12: every Activate logged 'could not read all six Legs' for 1.5 to 1.7 s. The firmware refreshes a resting Leg's current about once a second and the host discards readings older than 0.5 s, so six known Legs never last 2.0 s. Replaying the 2026-12-11 Leg 0 fault gives no trip. Owner approved a host fix: accept readings up to about 2.2 s old while the stream is live.

## Progress

- 2026-12-12: Fixed 2026-12-12 (host only): a Leg's Diagnostic current counts for up to 2.2 s while Telemetry is live; 3x, 8 A and 2.0 s unchanged. Replay: the 2026-12-11 Leg 0 fault trips at 2.00 s, six good Activates show no trip and 0 s unknown. A blind check now logs an ERROR. Unflown.
