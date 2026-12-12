---
id: BUG-217
kind: bug
title: After a Throw back the robot declines every lob for 1.7 s while at rest
status: complete
created: '2026-12-12'
updated: '2026-12-12T07:08:30Z'
owners: []
priority: high
effort: s
hardware: none
owner: none
radius: subsystem
diagnosis: confirmed
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-12-sitting-debrief-2.md
- logbook/2026-12-12-exchange-ready-gap-and-release-clock.md
filed_by: claude
---

Sitting 2026-12-12 (IDEA-16): the robot is ready 2.53 s after its release, but the Platform is back at rest after 0.81 s. The rest is a RETURN REST padded to FLOOR_LIFT_S 1.5 s. Lobs 34, 57, 61 and 69 fell into it, were declined for good, and came down on the still Platform. Owner approved skipping the padded rest.

## Progress

- 2026-12-12: Fixed 2026-12-12: no padded RETURN REST after a Throw back; the next Catch plans from where the record ends. Ready about 0.86 s after release (was 2.53 s). The OWN_THROW window now runs to release + 1.356 s (own Ball at the floor), so a lob first seen before that is still declined. Unflown.
