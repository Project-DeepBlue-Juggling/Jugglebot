---
title: "Bench Hand Sitting 2026-12-05 (evening) debrief: BUG-182's hold release passed its re-fly, 15 stale stops released at the arm edge and none moved the Hand; the afternoon's unexplained hold is explained; the probe's plan change is rough"
type: investigation
date: 2026-12-05
status: complete
phase: "Sitting debrief"
related_plan: stream-delivery-contract.md
related_issues: []
files_changed:
  - logbook/2026-12-05c-sitting-debrief.md
  - logbook/INDEX.md
  - docs/project-map.md
  - docs/runbook.md
  - docs/sitting-times.csv
  - map/sheets/2026-12-05-bench-hand-2.results.yaml
  - map/bug-stream-forwarder-keeps-a-stop-that-arrives-after-hold-clear.md
---

# Bench Hand Sitting 2026-12-05 (evening) debrief

Sheet `2026-12-05-bench-hand-2`, flown 21:46 to 22:09, the third Sitting of the day (the afternoon's is
`logbook/2026-12-05b-sitting-debrief.md`). Bench launch 21:53:36: log `~/.ros/log/2026-12-05-21-53-36-*`,
bag `~/Desktop/rosbags/2026-12-05_21-53-37`. Bench build `sitting/fw56-bench-r3` (FW 56, protocol 15, the
link read `56 (proto 15)` on all 5674 status messages). Top stop 10.40 rev. 68 injected cells: reduced
grid 20, full grid 48.

## Summary

| Item | Step | Measured | Verdict |
|---|---|---|---|
| BUG-182 | 12 | 68 of 68 cells re-armed; 15 arm edges released a stop kept from the armed period before, 3 with the Hand stopped away from rest, none moved the Hand before its stroke (at arm 0.300 rev, pre-stroke deviation at most 0.0105 rev); no stall STOP up to 120 ms with the plan unchanged; no MAX_DEVIATION latch, no Fault, no CLEAR_ERRORS | pass (owner confirmed), closed |

## Big picture

The hold release works on the real firmware. The disarm-edge stop raced the hold-clear cutoff fifteen
times in 68 disarms, three of them with the Hand stopped away from its start, which is exactly the case
that slewed the Hand this afternoon. Every one was released at the next arm edge and the Hand did not
move until its stroke. The firmware half repeated the afternoon: nothing stops up to 120 ms, the first
stall STOP comes at 140 ms (peak-up, down) and 160 ms (slow-top), no latch, no Fault.

The probe's verdict was not taken on trust this time: it was rebuilt from the firmware's STOP_EVENT
lines and the bag, and it agrees.

The afternoon's one unexplained cell is explained. The slow-top, 100 ms, plan-change hold did have a
firmware event: a tentative-refusal stop (I-FW-20), which the afternoon probe did not classify. This
evening the same cell and the 120 ms one show it by name, and no cell held without a firmware stop.

What was rough was the probe, not the stall work. Every jerk and shake the owner saw and heard was in a
plan-change cell, and comes from the probe's synthetic change: a 0.5 rev jump over 60 ms whose velocity
is not clamped. It drove the bench Hand to 39 A and commanded 70 rev/s. A planner Splice is admissible
and does not do this, though that was not proven from the firmware here. Owner: record it, no fix.

Next: the stall work (`offline/stall-fw56-int-r2`) is now clear of its bench blockers and is ready to be
prepared for a robot Sitting. Still unshown on FW 56 hardware: a staleness E-stop (guaranteed only from
350 ms), and the hold release on the Legs.

## Discussion

**The literal pass text.** The first clause says every cell's stroke runs to its planned top. The 8
peak-up cells at 140 and 160 ms peaked at 7.23 rev because the firmware stopped them in that same cell,
by design. The clause's target is a hold from an earlier armed period, and there was none. The owner
confirmed the pass on that reading.

**What "no hold frame on the wire" rests on.** It is inferred from the Hand not moving between the arm
and the stroke start and from the forwarder's release counter, not from a wire capture.

**What the owner saw, mapped to cells.** "Every other move jittery at the top, not reaching the bottom":
the peak-up plan-change cells (peak 9.54 against 9.40, end at 0.80 against 0.30). "About half the stroke,
then slowly down": the peak-up 140 and 160 ms stall stops at 7.23 rev (76 % of the stroke); the slow move
down is the next cell's park at 1 rev/s. "Strong jerk near the top" at 21:59 and "shake on the way down"
at 22:01:48: the slow-top and down plan-change cells, with no stall STOP at 120 ms and under. The clean
neighbours with the plan unchanged ran at 7 to 12 A. The shake's frequency is not resolvable from the
100 Hz bag.

**Roll-back.** The install was rebuilt from `main` at 22:03. The identity lines of steps 2 and 14 were
not pasted and no log holds them; the owner states the post-roll-back read printed
`fw_version=55 protocol_version=14`.

## Trapped-Ball scan

Not run: a bench Hand Sitting with no Tracker.

## Paperwork

- Sheet closed: BUG-182 pass. BUG-182 closed. Nothing merged: the defect and its fix exist only on the
  stall code line, which stays held for a robot Sitting.
- No Items filed. Records and learner Memory: unchanged (`python tools/runtime_records.py status`, all in step).

## Estimates

```
sheet                  launches   wall     hand  data-based    data err   hand err
2026-12-05-bench-hand-2        2     22       60          22         +1%      +177%
next sheet: data-based = hand-written x 0.36 (median wall/hand-written over 13 sheet(s))
```

## Verification

- 2026-12-05,
  `pytest tests/sim/test_logbook_front_matter.py tests/sim/test_logbook_index.py tests/sim/test_docs_links.py tests/sim/test_no_legacy_item_ids.py tests/sim/test_map_items.py tests/sim/test_map_items_rated.py tests/sim/test_sitting_sections.py tests/sim/test_mapkit_sheet.py -q`:
  535 passed, 42 skipped in 25 s. Documentation and map files only, so the named tests stand in for the gate; nothing was merged.
