---
id: BUG-221
kind: bug
title: A bump install wait blocked the skill tick 2.0 s and ended a Columns Attempt
status: inbox
created: '2026-12-12'
updated: '2026-12-12T06:18:10Z'
owners: []
priority: medium
hardware: none
diagnosis: hypothesis
area: skill-stack
blocked_by: []
links:
- logbook/2026-12-12-sitting-debrief-2.md
filed_by: claude
---

Sitting 2026-12-12 Attempt 1 (launch log lines 1497-1498): trajectory_node refused a bump in 8 ms but skill_node never saw the reply, waited the full 2.0 s (_SERVICE_WAIT_S) under the tick lock, then dispatched the next CATCH 1.2 s after its Landing: WINDOW_TOO_SHORT, -1.426 s, after 4/4 caught. Lost reply against a starved helper executor is unproven. First step: log request and reply times per install.
