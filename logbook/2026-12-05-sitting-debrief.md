---
title: "Bench Hand Sitting 2026-12-05 debrief: no verdict step flown; the stall probe stopped streaming inside its own arm call and the Hand current rows could never pass their stage's checks; both fixed, the probe rehearsed against the real bridge node"
type: investigation
date: 2026-12-05
status: complete
phase: "Sitting debrief"
related_plan: stream-delivery-contract.md
related_issues: []
files_changed:
  - logbook/2026-12-05-sitting-debrief.md
  - logbook/INDEX.md
  - docs/project-map.md
  - docs/runbook.md
  - docs/sitting-times.csv
  - map/sheets/2026-12-04-bench-hand.results.yaml
  - tests/hardware/hand_stream_bench.py
  - tests/hardware/hand_stroke_cut.py
  - tests/motion/test_sitting_stage_commands.py
  - tools/probes/fw54_bench_stall.py
  - tests/hardware/session_fw54_bench_b1.md
---

# Bench Hand Sitting 2026-12-05 debrief

Sheet `2026-12-04-bench-hand`, flown 2026-12-05 11:38 to 11:58. Three launches (11:43, 11:44, 11:45):
logs `~/.ros/log/2026-12-05-11-43-32-*`, `-11-44-03-*`, `-11-45-34-*`; bags
`~/Desktop/rosbags/2026-12-05_11-43-32`, `_11-44-03`, `_11-45-34`. Steps 2 to 13 ran the bench build
`sitting/fw56-bench-2026-12-04` (FW 56, protocol 15); steps 15 and 16 ran `main` (FW 55, protocol 14)
after the roll-back.

## Summary

| Item | Step | Measured | Verdict |
|---|---|---|---|
| FEAT-73 | 12 | Not flown. The reduced grid (step 11) aborted at cell 1 three times: `arm refused: no setpoint frame on :5557 within 0.5 s` | inconclusive (owner confirmed) |
| BUG-41 | 17 | Not flown. Step 16's `stroke_cut` command was refused before the Hand bring-up; the two step 15 triangles hold no current | inconclusive (owner confirmed) |

Usable from the Sitting: the bench Hand's top stop, 10.45 rev (step 5); FW 56 flashed, identified
(`56 (proto 15)` on `/link_status`) and rolled back; fault injection off by default and armed only with
its marker (bags 11-44-03 and 11-45-34). The roll-back image was read back during the debrief:
`fw_version=55 protocol_version=14`.

## Big picture

Nothing was measured on the Hand today, and nothing was damaged: both blockers refused before any
stroke. What the Sitting did find is two instruction sets that had never been run end to end.

The stall probe could not arm. It published Setpoint frames only from its own loop and then blocked
inside the arm call, while the bridge waits half a second for a fresh frame at every arm. That is
deterministic, and fixing it alone would not have been enough: the next armed cell would have ended in
a staleness E-stop, because the probe also went a full second without frames while still armed. The
probe now streams from its own thread through the arm and the disarm, checks that each injected stall
really happened, and can no longer print PASS on an aborted run. It ran 20 of 20 reduced-grid cells
against the real bridge node and stream forwarder on loopback with a fake can-bridge.

The step 6 twin verdict was a real result. The sheet's prediction was computed for a 6.0 rev top stop;
at the measured 10.45 rev the twin stops at 140 ms in two phases. So FEAT-73's criterion is predicted
to fail by one grid point on a full-length stroke, and the owner chose to let the bench judge it.

BUG-41's rows were written from a rule of thumb and never planned: the stage they use cannot fly a
peak below 57 rev/s, and no bench CSV recorded current. Both are fixed on `main`. The rows now fly as
data, with constant-acceleration windows of only about 130, 54 and 35 ms, so the 2000 rev/s2 row may
not resolve.

Next: FEAT-73 flies the reduced grid, the full grid, then the 200 and 240 ms tail, from branch
`sitting/fw56-bench-r2`. BUG-41 flies its two triangles again and four `stroke_cut` rows from `main`.
Both ride on one new bench-hand sheet. Fly with the box quiet: under heavy load the rehearsal saw 64
to 72 ms gaps between frames while armed.

## Discussion

**Two first readings were withdrawn.** The step 6 FAIL looked like Jetson load (the wire check
printed a 186 ms gap for a 120 ms request). It is not: the twin runs on simulated time, the offline
run at `--top-stop 10.45` reproduces the owner's output line for line, and `--top-stop 6.0` reproduces
the sheet's prediction. The 185 ms gap also repeats on an idle box, so it is systematic and still
unexplained (BUG-181). And step 16 looked like a mistyped flag; it is a design gap: `stroke_cut` is
the Hand C1-stop test, its upstroke mode needs a peak of at least 57 rev/s, and all four commands of
steps 16 and 17 would have been refused.

**Why the arm refusal was certain.** In forwarder mode the bridge opens a fresh subscriber at each arm
and accepts only a frame published after it connected. The probe's arm call was synchronous and
nothing else published, so no frame could arrive. Reproduced offline 3 of 3 with the unmodified code;
a threaded 40 Hz stream passed 20 of 20. The step 10 preflight never streams or arms, so it could not
see it. The other bench tool, `hand_stream_bench.py`, has streamed from a background thread through
its arm since 2026-09-02 for this exact reason; the probe did not copy that.

**What the fix closes beyond the first refusal** (each would have stopped the Sitting in turn): the
stroke clock was set before the arm, so a slow arm would have handed the firmware a mid-stroke first
frame; about 1 s without frames while armed at the end of each cell, against the 250 ms staleness
bound; the next cell's Hand move sent within milliseconds of a disarm (the probe now waits 0.5 s; the
bridge-side cause is BUG-180); the stall request's reply never read, so a refused stall counted as
"no STOP"; a verdict that passed vacuously on zero completed cells. An independent audit of the fix
then found the disarm reply unchecked and two shutdown paths that stopped the stream too early; those
are fixed too. Its fourth finding, that the hold-to-stroke join rewrote committed Knots, was checked
and is wrong: the stroke plan holds its start for its first 0.5 s, so the first stroke frame matches
the hold frame Knot for Knot. A test now pins that.

**Tradeoffs the owner accepted (2026-12-05).**
- Main grid capped at 160 ms. A stall of D leaves a measured wire gap of about D + 65 ms, so 160 ms
  sits about 25 ms under the staleness E-stop. 200 and 240 ms fly last as a tail that expects that
  E-stop; the probe stops at the first fault and never clears errors or moves the Hand itself.
- Full stroke from the measured top stop (0.30 to 9.45 rev), because long fast strokes are what a
  Throw does. FEAT-73's pass text is unchanged although the twin predicts it fails at 140 ms.
- BUG-41's rows at peak 57 and cut 52 are flown as data; its pass text is unchanged. Current comes
  from the bench CSV's new `iq_measured` column, a cached sample about every 9 to 10 ms.

**Smaller sheet defects, fixed in the runbook.** Step 3's command never prints a bridge identity on
any tree, and a protocol 15 tree cannot decode a protocol 14 board, so the pre-flash FW 55 read never
happened; it is now an identity query run from `main` before the checkout. Step 8c and 9b used
`ros2 topic echo` piped to `head`, which timed out or cut the wanted key off; they now print only the
wanted keys.

**Not proven offline.** The firmware's STOP, hold and staleness behaviour on the wire, the real gap
of a stall over UDP, the stale tail, and timing on the loaded Jetson stay for the bench. The probe's
preflight still validates frames with a pump setting that is not production's.

## Trapped-Ball scan

Not run: a bench Hand Sitting with no balls and no Tracker.

## Paperwork

- Sheet closed: both verdicts derived from the logs and confirmed by the owner as inconclusive.
- Landed on `main`: the BUG-41 bench-script fixes (iq columns, `--validate-only`, the refusal message,
  the Item's `## Sitting` rows, the new sheet-command test) and FEAT-73's `## Sitting` section.
- Held on branch `sitting/fw56-bench-r2` (the bench build plus the probe fix, the runbook and the
  audit fixes): it is what the next Sitting checks out; it lands with the stall work, not before.
- Filed: BUG-180 (`hand_move_to` is sent before the wire reads disarmed), BUG-181 (the D + 65 ms wire
  gap, and the twin not modelling the staleness E-stop).
- No records or learner Memory changed (`python tools/runtime_records.py status`: all in step).
- One agent ran the read-only bridge identity query against the powered board during the debrief,
  against its brief. Nothing was commanded.

## Estimates

```
sheet                  launches   wall     hand  data-based    data err   hand err
2026-12-04-bench-hand         2     20      120          46       +129%      +494%
next sheet: data-based = hand-written x 0.37 (median wall/hand-written over 11 sheet(s))
```

## Verification

- Default gate before the BUG-41 commit (2026-12-05, `flock /tmp/jugglebot-tests.lock ./run_tests.sh`):
  12550 passed, 1 failed, 53 skipped in 912 s, 9 serial passed. The failure was the map's 500-character
  block cap on the Item's new bullet; after splitting it,
  `pytest tests/sim/test_map_items.py tests/motion/test_sitting_stage_commands.py tests/sim/test_sitting_sections.py tests/sim/test_mapkit*.py -q`:
  318 passed. The full gate was not rerun after that markdown-only edit.
- Probe, on `sitting/fw56-bench-r2` (2026-12-05): `pytest tests/motion/test_fw54_bench_stall_probe.py -q`:
  19 passed; the runbook's gating set of four test files: 126 passed in 87 s. The four new behaviour
  tests fail on the pre-fix probe.
- Rehearsal (2026-12-05, real `teensy_bridge_node` and stream forwarder from the branch, fake
  can-bridge on loopback, `--grid reduced`): 20 of 20 cells OK; with disarms forced to fail the output
  stayed armed 5.6 s and 8.9 s with the end hold streaming throughout.
- Full tier on the bench build branch `sitting/fw56-bench-r2` at 1d756dfc (2026-12-05,
  `flock /tmp/jugglebot-tests.lock ./run_tests.sh --full`, box at load 37): **red**, 258 failed and
  12553 passed in 2520 s, then 5 failed and 13 passed serial. 218 of the failures are
  `tests/motion/test_skills_beats.py` golden traces and most of the rest pin the default frame depth:
  the branch is a build product whose config commit sets `frame_knots` 7 and `committed_knots` 4, so
  those fail by design; the budget and lateness tests are load. No failure is in the probe's test file,
  and the three commits made today touch only the probe, its test and the runbook. The same three
  commits are being gated on the code line under the build (`offline/stall-fw56-int-r2`); that result
  is not in this entry.
- This commit (2026-12-05,
  `pytest tests/sim/test_logbook_front_matter.py tests/sim/test_logbook_index.py tests/sim/test_docs_links.py tests/sim/test_no_legacy_item_ids.py tests/sim/test_map_items.py tests/sim/test_sitting_sections.py tests/sim/test_plans_index.py -q`):
  102 passed in 83 s. Documentation and map files only, so the named tests stand in for the gate.
