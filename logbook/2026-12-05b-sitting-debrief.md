---
title: "Bench Hand Sitting 2026-12-05 (afternoon) debrief: FW 56 rode through every stall up to 120 ms and stopped where the twin said; a host forwarder defect held three re-arms at a stale position; the probe miscounted STOPs; the Hand current rows were under-sampled"
type: investigation
date: 2026-12-05
status: complete
phase: "Sitting debrief"
related_plan: stream-delivery-contract.md
related_issues: []
files_changed:
  - logbook/2026-12-05b-sitting-debrief.md
  - logbook/INDEX.md
  - docs/project-map.md
  - docs/runbook.md
  - docs/sitting-times.csv
  - map/sheets/2026-12-05-bench-hand.results.yaml
---

# Bench Hand Sitting 2026-12-05 (afternoon) debrief

Sheet `2026-12-05-bench-hand`, flown 15:05 to 15:43, the second Sitting of the day (the morning's is
`logbook/2026-12-05-sitting-debrief.md`). Three launches (15:16:16, 15:16:38, 15:18:02): logs
`~/.ros/log/2026-12-05-15-16-16-*`, `-15-16-38-*`, `-15-18-02-*`; bags
`~/Desktop/rosbags/2026-12-05_15-16-16`, `_15-16-38`, `_15-18-02`. Steps 3 to 16 ran the bench build
`sitting/fw56-bench-r2` (FW 56, protocol 15); steps 18 to 23 ran `main` after the roll-back. Top stop
measured 10.40 rev. 71 injected cells flew: reduced grid 20, full grid 48, stale tail 3.

## Summary

| Item | Step | Measured | Verdict |
|---|---|---|---|
| FEAT-73 | 12 | No stall STOP at any delay up to 120 ms; first stall STOP at 140 ms (peak-up, down) and 160 ms (slow-top, plan unchanged), as the twin predicted; no MAX_DEVIATION latch, no Fault in 71 cells; hold within 9.7 ms of its event | pass (owner flip from the derived fail), closed |
| BUG-41 | 23 | Up-going offset 1.47 A at 2 rev/s and 1.28 A at 6 rev/s; c1 0.0070 to 0.0103 A per rev/s2; the 71 g ball adds 2.4 to 3.2 A; only the 500 rev/s2 row resolves | inconclusive (owner confirmed) |

The derived FEAT-73 verdict was fail, on two clauses of the literal text: down / D140 / plan unchanged
STOPs (the 140 ms bound sits 3 ms outside the 170 ms cover), and three re-arms did not give the Hand
back (BUG-182, a host defect). The owner's ruling: the Item asked whether the firmware behaves as
designed, it does, so the Item passes and the discrepancy is recorded here and on BUG-182.

## Big picture

The firmware half of the stall work did what it was built to do. A Setpoint frame up to 120 ms late
no longer stops the Hand in any phase of a full-length stroke, the first stop comes at 140 or 160 ms
exactly where the twin put it, and no cell faulted or latched. FEAT-73 is closed on that.

The Sitting also found the reason the stall work cannot fly on the robot yet. Every disarm makes the
firmware stop the stream and report it. Seven times in seventy that report reached the stream
forwarder after the bridge had cleared its holds, so the forwarder kept it; three of those times the
Hand had stopped away from its start, and at the next arm the forwarder held the Hand at the old
position. The firmware slewed it there, 0.30 to 2.376 rev at 1 rev/s, while armed, and the stroke
never ran. On the robot the same path covers the Legs. This is BUG-182; the owner chose the fix
(release every held stop at the arm edge) and it is being made on the stall code line.

Two measurements were wrong and one guard is weaker than its text. The probe's "STOP in every cell"
was a counting error of this morning's probe fix. The staleness E-stop never came at 240 ms because
the firmware checks it ten times a second, so it is guaranteed only from about 350 ms; the invariant
text is being corrected to say so (owner). And BUG-41's current rows were sampled once per 25 ms
frame, so only the slowest row resolves and the brake current, the Item's headline, is a lower bound.

Next: BUG-182's fix, then the probe's stop counting, then a bench re-fly of the grid on a new bench
build (its `## Sitting` section is written). BUG-41 was closed later the same day by owner decision, with no re-fly: the
capture fit of 2026-11-25 already answers it and the Throw envelope is conservative.

## Discussion

**The first reading of the grid was withdrawn.** The probe printed `stop=1 RESUME` in 19 of 20
reduced-grid cells and a first STOP delay of 30 ms in every phase of the full grid. That is not what
the firmware did. Each cell counted the first STOP event after its arm reply, and that event is the
firmware's RESUME for the previous cell's disarm stop: the recorded stop time relative to the stroke
start is tens of seconds negative, and the only `stop=0` row is the launch's first arm. Judged from
the firmware's own STOP_EVENT lines, the full-grid map is:

| phase, plan | first stall STOP (ms) | twin |
|---|---|---|
| peak-up, unchanged or changed | 140 | 140 |
| slow-top, unchanged | 160 | 160 |
| slow-top, changed | 140 | 140 |
| down, unchanged | 140 | 140 |
| down, changed | 160 (the D140 cell was held at a stale position, so it is no measurement) | 140 |

The owner saw "most strokes smooth, some with a brief hitch", which fits: the hitches are the 140 and
160 ms cells. The probe's failed "hold within 25 ms" line is the same artefact: on the real held
stops the forwarder's lifetime maximum was 9.7 ms.

**The stale hold (BUG-182).** The bridge takes its hold-clear cutoff from two disarmed heartbeats.
The firmware's own disarm-edge stop can be entered after that cutoff (measured: entry at +144 ms,
cutoff at +139 or +197 ms). A stop entered after the cutoff survives into the next armed period. It
is harmless when the Hand stopped at its start (4 of the 7) and takes over the next arm when it did
not (3 of 3: after full-grid cell 64, and both tail cells 68 and 69). The owner's "stopped low and
stayed" in the tail is this, not a stall stop. Reproduced offline on the branch's hold logic with
the bench timings, 6 of 6 cases matching. The offline rehearsal rig could not have shown it: its
fake can-bridge never stops, so it produces neither the disarm stop nor the RESUME.

**Why no staleness E-stop at 240 ms.** The forwarder's gap line gives the real gap as about D + 29
ms on the bench (229 ms at 200, 269 ms at 240), not the D + 65 ms the loopback wire check suggested
(BUG-181: the extra is in the wire check). 229 ms is under the 250 ms bound. 269 ms is over it, but
the staleness check runs in the 10 Hz fault task, so a gap between 250 and 350 ms trips only if a
tick lands in the overshoot: about one chance in five per cell, and both 269 ms cells missed. The guard's
deterministic bound is therefore 350 ms. This dates from FW 34, not FW 56. In those cells the Hand
was already stopped and held by the cover. Not provable from these logs: the tick phase in the two
cells, so a hole beyond the sampling explanation cannot be excluded. No staleness E-stop has yet
been shown on FW 56 hardware; the bench cap of 300 ms cannot reach a guaranteed trip.

**One cell is unexplained.** Reduced-grid cell 15 (slow-top, 100 ms, plan change) took a forwarder
hold of 78 frames with no firmware stall STOP, and the Hand stayed at the top until the disarm. The
same cell in the full grid was clean. It is recorded on BUG-182 for the re-fly.

**BUG-41.** The bench CSV writes one row per 25 ms Setpoint frame, so the current columns added this
morning hold about 5, 2 and 2 samples per ramp at 500, 1000 and 2000 rev/s2 (the drive reports about
every 9 to 10 ms), and the 12 to 22 ms firmware brake holds one or two. The friction and hold offsets
are resolved and in range, and the ball adds the current its mass predicts. c1 sits at or above the
top of its window on the one row that resolves; the 15 % agreement clause cannot be judged. Brake:
median 4.6 A, maximum 18.3 A sampled, against 35 to 45 A from this fit's c1 at 4500 rev/s2 (the Item quotes 35 to 40 A from the envelope
model): a lower bound, so
the Item's hypothesis is neither confirmed nor refuted. The ball row's file is identified by order
and by its extra current; its report is identical to the plain 1000 row.

**Owner decisions (2026-12-05).**
- FEAT-73 passes: the firmware behaved as designed; the literal-text discrepancy is recorded.
- BUG-182: fix now, by releasing every held stop at the arm edge. The second guard offered (refuse a
  hold frame far from the encoder at arm) was not taken.
- The re-fly's "plan unchanged" bound is 120 ms at every phase, 20 ms inside the cover, where
  FEAT-73 had 136 and 140.
- I-FW-1's text is to be corrected to what the firmware enforces (250 ms plus one fault-task
  period); the firmware is not changed.
- BUG-41: fix the logging and re-fly on a minimal sheet. Superseded the same day: closed with no
  re-fly (the model is conservative for peak current; revisit its inertia at the Apex Ladder).

## Trapped-Ball scan

Not run: a bench Hand Sitting with no Tracker.

## Paperwork

- Sheet closed: FEAT-73 pass (owner flip), BUG-41 inconclusive. Steps 12 and 23 carried their notes
  in the results file's verdict section.
- FEAT-73 closed. Nothing merged: its branch is a bench build product, and the stall work stays held
  on `offline/stall-fw56-int-r2` until BUG-182 is fixed and re-flown.
- Filed: BUG-182 (the stale hold, high, with its `## Sitting` section). Progress notes on BUG-41 and
  BUG-181. BUG-180: 73 Hand moves, none rejected, no reproduction.
- Roll-back: protocol 14 proven (the BUG-41 rows decoded `main`'s telemetry) and the install rebuilt
  from `main` at 15:33 (matches `main`). No note holds the identity line, so FW 55 exactly rests on
  the flash step having run.
- The owner ran steps 14 and 15 although the first tail cell printed NO-STALE and the sheet said to
  skip them. No harm: the Hand was resting mid-stroke at 2.376 rev and the park put it back.
- Records and learner Memory: unchanged (`python tools/runtime_records.py status`, all in step).

## Estimates

```
sheet                  launches   wall     hand  data-based    data err   hand err
2026-12-05-bench-hand         2     37      120          45        +20%      +223%
next sheet: data-based = hand-written x 0.37 (median wall/hand-written over 12 sheet(s))
```

## Verification

- This commit (2026-12-05,
  `pytest tests/sim/test_logbook_front_matter.py tests/sim/test_logbook_index.py tests/sim/test_docs_links.py tests/sim/test_no_legacy_item_ids.py tests/sim/test_map_items.py tests/sim/test_sitting_sections.py tests/sim/test_plans_index.py -q`):
  102 passed in 24 s. Documentation and map files only, so the named tests stand in for the gate; nothing
  was merged.
- The fixes that follow (BUG-182's hold release, the probe's stop counting, the bench script's
  native-cadence current log, the I-FW-1 text) land as their own commits carrying this entry's
  trailer, each with its own test triple.
