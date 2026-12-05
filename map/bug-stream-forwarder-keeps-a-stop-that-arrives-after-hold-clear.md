---
id: BUG-182
kind: bug
title: Stream forwarder keeps a stop that arrives after hold-clear and holds the next arm at the old position
status: in_progress
created: '2026-12-05'
updated: '2026-12-05T05:09:10Z'
owners: []
priority: high
effort: m
hardware: bench-hand
owner: hands
radius: subsystem
diagnosis: confirmed
area: can-bridge
blocked_by: []
links:
- logbook/2026-12-05b-sitting-debrief.md
- feature-bench-validate-fw-54-with-injected-delivery-stalls-on-the
- plans/active/stream-delivery-contract.md
filed_by: claude
---

Found at the bench Hand Sitting of 2026-12-05 (afternoon, sheet 2026-12-05-bench-hand, FEAT-73). Host side of the stall work (FW 56 branch), not the firmware.

Every disarm makes the firmware stop the stream and send a STOP event. In 7 of 70 disarms that event reached the stream forwarder after the bridge's hold-clear cutoff, so the forwarder kept the stop.

When the Hand had stopped away from its start (3 of those 7: full grid down D140 with a plan change, and both stale-tail cells), the forwarder replaced the next arm's stream with hold frames at the old position. The firmware slewed the Hand 0.30 to 2.376 rev at 1 rev/s while armed, and the stroke never ran.

On the robot the same path covers the Legs: a Leg stop away from the Active pose, then a re-arm, would slew the Platform to the old position. The stall work must not fly on the robot until this is fixed and re-flown.

Reproduced offline on the hold logic, 6 of 6 cases matching the bench. Fix (owner, 2026-12-05): release every held stop at the arm edge and ignore a stop whose entry precedes it. Evidence and the reproduction: logbook/2026-12-05b-sitting-debrief.md.

Also open from the same grid: reduced-grid cell 15 (slow-top, 100 ms, plan change) took a forwarder hold with no firmware stall STOP; the same cell in the full grid was clean. Cause not found.

## Sitting

- setup: bridge-cycled, armed
- why: the forwarder must never hold a new armed period at a stop from the one before; the fix is proven offline only, and the bench is where the firmware's disarm stop really races the hold-clear.
- do:
  - Fly FEAT-73's bench procedure again on the bench build that carries the hold fix and the probe's corrected stop counting (branch to be named here once it is gated): `tests/hardware/session_fw54_bench_b1.md` in order, reduced grid then full grid, D up to 160 ms.
  - No stale tail: the staleness E-stop is only guaranteed from 350 ms, above the bench cap.
  - Afterwards roll back to FW 55 and `main` as the runbook says.
- pass: in every cell the stroke runs to its planned top after the re-arm (no hold frame from an earlier armed period, Hand peak within 0.2 rev of the plan); no STOP for an injected delay up to 120 ms at any phase with the plan unchanged; in every cell no MAX_DEVIATION latch and no Fault, and recovery by disarm and re-arm with no CLEAR_ERRORS.
- record: the probe CSVs and verdict pages; the count of disarm stops that arrived after the hold-clear cutoff and what each next cell did; the first stall STOP delay per phase from the firmware STOP_EVENT lines; whether the slow-top 100 ms plan-change cell took a hold.
- minutes: 60

## Progress

- 2026-12-05: Fix under way on offline/stall-fw56-int-r2 (owner, 2026-12-05: release at the arm edge); a test built from the bench timings pins it. Needs the bench re-fly in its Sitting section before the stall work may fly on the robot.
