---
id: BUG-181
kind: bug
title: Injected delivery stall leaves a wire gap of D plus 65 ms where D plus 25 ms is predicted, and the twin does not model the staleness E-stop
status: in_progress
created: '2026-12-05'
updated: '2026-12-05T06:18:51Z'
owners: []
priority: medium
effort: s
hardware: none
owner: none
radius: local
diagnosis: unknown
area: tests-tooling
blocked_by: []
links:
- logbook/2026-12-05-sitting-debrief.md
- feature-bench-validate-fw-54-with-injected-delivery-stalls-on-the
- logbook/2026-12-05b-sitting-debrief.md
filed_by: claude
night_skip: owner-session
night_skip_on: '2026-12-06'
night_skip_note: The wire check and the firmware twin live on the day Session's offline/stall-fw56-int line, not on main; the night cannot build them.
---

Found in the 2026-12-05 bench Sitting debrief (FEAT-73). The stall probe's wire check measures a gap of 185 ms for a 120 ms injected stall and 112 ms for 60 ms, on an idle box, every time. The model predicts about 25 ms plus D.

The extra 40 to 65 ms is unexplained. Candidates: the wire check's own 50 ms blocking receive, or the forwarder's post-wake hold.

It matters because the firmware's SETPOINT_STALE E-stop is at 250 ms, so a 160 ms cell sits about 25 ms under it. The next bench grid records the real gap per cell.

Separately, the firmware twin models only the Hand MAX_DEVIATION rule, so its dry-run cannot predict a staleness E-stop at long delays.

## Progress

- 2026-12-05: Bench, 2026-12-05: the forwarder's own gap line gives about D plus 29 ms (172 at 140, 189 at 160, 229 at 200, 269 at 240), not the D plus 65 ms of the loopback wire check, so the extra is in the wire check. Gaps under 170 ms are not printed. The twin still does not model the staleness E-stop.
