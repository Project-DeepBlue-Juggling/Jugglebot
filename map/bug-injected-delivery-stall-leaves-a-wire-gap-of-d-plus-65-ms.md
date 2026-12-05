---
id: BUG-181
kind: bug
title: Injected delivery stall leaves a wire gap of D plus 65 ms where D plus 25 ms is predicted, and the twin does not model the staleness E-stop
status: inbox
created: '2026-12-05'
updated: '2026-12-05T02:10:26Z'
owners: []
priority: medium
effort: s
hardware: none
radius: local
diagnosis: unknown
area: tests-tooling
blocked_by: []
links:
- logbook/2026-12-05-sitting-debrief.md
- feature-bench-validate-fw-54-with-injected-delivery-stalls-on-the
filed_by: claude
---

Found in the 2026-12-05 bench Sitting debrief (FEAT-73). The stall probe's wire check measures a gap of 185 ms for a 120 ms injected stall and 112 ms for 60 ms, on an idle box, every time. The model predicts about 25 ms plus D.

The extra 40 to 65 ms is unexplained. Candidates: the wire check's own 50 ms blocking receive, or the forwarder's post-wake hold.

It matters because the firmware's SETPOINT_STALE E-stop is at 250 ms, so a 160 ms cell sits about 25 ms under it. The next bench grid records the real gap per cell.

Separately, the firmware twin models only the Hand MAX_DEVIATION rule, so its dry-run cannot predict a staleness E-stop at long delays.
