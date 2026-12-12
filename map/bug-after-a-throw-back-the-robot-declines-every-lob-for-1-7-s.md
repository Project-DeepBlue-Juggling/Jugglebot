---
id: BUG-217
kind: bug
title: After a Throw back the robot declines every lob for 1.7 s while at rest
status: inbox
created: '2026-12-12'
updated: '2026-12-12T06:12:31Z'
owners: []
priority: high
hardware: none
diagnosis: confirmed
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-12-sitting-debrief-2.md
filed_by: claude
---

Sitting 2026-12-12 (IDEA-16): the robot is ready 2.53 s after its release, but the Platform is back at rest after 0.81 s. The rest is a RETURN REST padded to FLOOR_LIFT_S 1.5 s. Lobs 34, 57, 61 and 69 fell into it, were declined for good, and came down on the still Platform. Owner approved skipping the padded rest.
