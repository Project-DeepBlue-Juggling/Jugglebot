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
  - 'Before any checkout, on `main` with the launch down, read the bridge identity (runbook item 2, `tests/hardware/session_fw54_bench_b1.md` on the bench build): it must print `BridgeIdentity fw_version=55 protocol_version=14`; the operator pastes the printed line into the sheet note.'
  - 'Build the bench build `sitting/fw56-bench-r3` (expected tip a38070d8): `git fetch`, checkout, `git merge --ff-only origin/sitting/fw56-bench-r3`; stop unless `git log --oneline -1` starts with a38070d8. Then `python config/generate_config.py` (it changes nothing) and the colcon build.'
  - Power the bench Hand, home it, then slide the carriage to the top stop by hand and read its position as T (runbook items 4 to 6); every later `--top-stop` uses that T.
  - 'Twin dry-run at the operator''s T (`fw54_bench_stall.py --dry-run --top-stop T`, reduced grid then full): every criterion line must read PASS at T near 10.40; stop if one FAILs, and if T is more than 0.3 rev from 10.40 stop before the flash and ask the owner.'
  - 'Flash FW 56 (`pio run -e teensy41 -t upload`, bare), then the launch checks: injection refused without its marker, off by default, then the bench launch with `bench_stream_probe:=true`; the link must read `56 (proto 15)`.'
  - 'Fly with the box quiet (`uptime` load under about 4), park the Hand at 0.30 rev, then the probe preflight (`--validate-only --top-stop T`): it must pass before any cell runs.'
  - 'Reduced grid (20 cells, `--grid reduced`): the header must read PASS before the full grid.'
  - 'Full grid (48 cells, D up to 160 ms, the verdict): `fw54_bench_stall.py --top-stop T`. A HIJACK, ABORT or NO-STALL cell ends the run: read the status, do not re-run, stand down.'
  - Stand the launch down.
  - 'Roll back to `main`, its build and FW 55 as the runbook says (section 5); read the bridge identity again from main''s tree: it must print `fw_version=55 protocol_version=14`, pasted into the sheet note.'
- pass: in every cell the stroke runs to its planned top after the re-arm (no hold frame from an earlier armed period, Hand peak within 0.2 rev of the plan); no STOP for an injected delay up to 120 ms at any phase with the plan unchanged; in every cell no MAX_DEVIATION latch and no Fault, and recovery by disarm and re-arm with no CLEAR_ERRORS.
- record: the probe CSVs and verdict pages; the count of disarm stops that arrived after the hold-clear cutoff and what each next cell did; the first stall STOP delay per phase from the firmware STOP_EVENT lines; whether the slow-top 100 ms plan-change cell took a hold.
- minutes: 60

## Progress

- 2026-12-05: Fix under way on offline/stall-fw56-int-r2 (owner, 2026-12-05: release at the arm edge); a test built from the bench timings pins it. Needs the bench re-fly in its Sitting section before the stall work may fly on the robot.
