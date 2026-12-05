---
id: BUG-182
kind: bug
title: Stream forwarder keeps a stop that arrives after hold-clear and holds the next arm at the old position
status: complete
created: '2026-12-05'
updated: '2026-12-05T11:19:02Z'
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
- logbook/2026-12-05c-sitting-debrief.md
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

## Sitting result (2026-12-05 22:18)

- verdict: pass
- notes (split into bullets):
  - At about 21:59 there were a few moves (only seemingly ever other one, while this was happening) that had a pretty strong jerk action right near the top of the stroke. Then at 20:01:48, every other moved would shake a bit on its way down, most aggressively (audibly) at around 2/3 of the way down.
  - Ended with: FW 56 bench stall verdict (bench, 48 of 48 planned cells): PASS PASS every one of the 48 planned cells ran OK and its stroke ran (no ABORT, HIJACK,
  - NO-STALL or missing cell) PASS no stall STOP for D <= 120 ms at any phase with the plan unchanged PASS no MAX_DEVIATION latch and no Fault in ANY cell PASS recovery by disarm and re-arm alone (no CLEAR_ERRORS) in every cell INFO disarm-edge STOPs (non-RESUME, entry after the disarm request: the firmware's lane cover expiring at rest;
  - never counted as a stall STOP): 96 event(s) in 48 of 48 cell(s) INFO RESUME events seen at an arm (entry before the arm request: the previous period's): 96 INFO arm edges that released a hold/stop/pending group (fwd_hold_arm_releases): 10 of 48 cell(s) INFO forwarder holds with NO stall STOP event (a predicted hold; its stroke stops short,
  - so the peak check is waived): none INFO Hand group refusal latch (resume refused after a STOP, cleared by disarm/re-arm; NOT a MAX_DEVIATION latch, not a criterion): 4 cell(s): peak-up/D140/nochg; peak-up/D140/chg; down/D140/nochg; down/D140/chg INFO stall STOPs: 13; took a hold: 12; no hold: slow-top/D160/nochg (event->hold max 9.7 ms; on the bench only the forwarder-LIFETIME max,
  - which also covers disarm-edge holds: an upper bound, not a criterion) INFO stall STOP entry relative to the /fwd_fault_delay call (ms): min 127 max 172 (n=13) first stall STOP delay D (ms) per phase / plan change [BUG-182 pass: none at D <= 120 with the plan unchanged;
  - the other cells are data]: peak-up nochg 140 peak-up chg 140 slow-top nochg 160 slow-top chg 100 down nochg 140 down chg 140 max_dev_value 0.0000 rev (bench: FROZEN at a MAX_DEVIATION latch crossing, 0 = none crossed; not a per-cell peak,
  - not comparable with the twin's deviation) -> /home/jetson/Desktop/Jugglebot/temp/probes/fw54_bench_stall_bench_20261205_220239.csv probe exit 0 (sheet 2026-12-05-bench-hand-2, step 12) [derived: temp/probes/fw54_bench_stall_bench_20261205_215648.csv and _220239.csv, rebuilt independently from ~/.ros/log/2026-12-05-21-53-36-*/launch.log and bag 2026-12-05_21-53-37: 68 of 68 cells re-armed;
  - 15 arm edges released a stop kept from the armed period before, 3 of them with the Hand stopped away from rest, and none moved the Hand before its stroke (at arm 0.300 rev, pre-stroke deviation at most 0.0105 rev); no stall STOP at any delay up to 120 ms with the plan unchanged (first at 140 ms peak-up and down, 160 ms slow-top); no MAX_DEVIATION latch, no Fault, no CLEAR_ERRORS.
  - The 8 peak-up cells at 140 and 160 ms peaked at 7.23 rev: a designed stall STOP in that same cell, not a hold from an earlier period. No hold frame on the wire is inferred from Hand motion, not from a wire capture.]

## Progress

- 2026-12-05: Fix under way on offline/stall-fw56-int-r2 (owner, 2026-12-05: release at the arm edge); a test built from the bench timings pins it. Needs the bench re-fly in its Sitting section before the stall work may fly on the robot.
- 2026-12-05: Passed at the bench Sitting of 2026-12-05 (evening): 15 arm edges released a stop kept from the armed period before, 3 with the Hand away from rest, none moved the Hand; 68 of 68 cells re-armed. The fix (9dc27219) lives on offline/stall-fw56-int-r2 and lands with the stall work.
