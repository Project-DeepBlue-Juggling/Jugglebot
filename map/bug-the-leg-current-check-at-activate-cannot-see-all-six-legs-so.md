---
id: BUG-216
kind: bug
title: The Leg current check at Activate cannot see all six Legs, so it can never trip
status: inbox
created: '2026-12-12'
updated: '2026-12-12T06:12:28Z'
owners: []
priority: high
hardware: none
diagnosis: confirmed
area: can-bridge
blocked_by: []
links:
- logbook/2026-12-12-sitting-debrief-2.md
filed_by: claude
---

Sitting 2026-12-12: every Activate logged 'could not read all six Legs' for 1.5 to 1.7 s. The firmware refreshes a resting Leg's current about once a second and the host discards readings older than 0.5 s, so six known Legs never last 2.0 s. Replaying the 2026-12-11 Leg 0 fault gives no trip. Owner approved a host fix: accept readings up to about 2.2 s old while the stream is live.
