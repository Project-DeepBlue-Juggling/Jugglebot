---
title: "Bench Hand Sitting 2026-12-12 debrief: the catch-up pattern runs clean through a 30 ms late Setpoint frame where a skipped frame stops the stream, on all 36 cells as the twin predicted (FEAT-80 passes); the bridge had to be reflashed to clear a CAN_BUS_DOWN latch after the loom swap"
type: investigation
date: 2026-12-12
status: complete
phase: "Sitting debrief"
related_plan: emitter-process.md
related_issues: [FEAT-80, FEAT-79, BUG-215, FEAT-81]
files_changed:
  - logbook/2026-12-12-sitting-debrief.md
  - logbook/INDEX.md
  - docs/project-map.md
  - docs/runbook.md
  - docs/sitting-times.csv
  - map/sheets/2026-12-12-bench-hand-2.results.yaml
---

# Bench Hand Sitting 2026-12-12 debrief

## Summary

One Item, FEAT-80, on the bench Hand with branch `offline/emit-catch-up` (2e9ad8c4), can-bridge v56, frame depth 3/3, top stop measured 10.40 rev. Sheet `2026-12-12-bench-hand-2`, all steps done. The grid ran from 14:17 to 14:22 on the third launch of the day.

| Item | Step | Derived | Measured |
|---|---|---|---|
| FEAT-80 | 8 | pass (owner flipped a literal inconclusive) | 36 of 36 cells ran. Catch-up: no STOP_EVENT at 20 and 30 ms in all three phases and both gaps (12 cells). Skip: clean at 20 ms, stops at 30 ms in every phase. Both stop at 40 and 50 ms. No MAX_DEVIATION latch, no Fault, every cell re-armed by disarm and re-arm alone. Stop or clean matches the twin in 36 of 36 cells. |

Nothing merged. `offline/emit-catch-up` stays held: FEAT-79 flies it on the robot. FEAT-80 is closed.

Data: `temp/probes/fw54_bench_stall_bench_20261212_142150.csv` and `.txt`, `temp/logs/catchup_bench_2.txt`, `temp/logs/launch_2026-12-12_1.log` (two launches, 14:12 and 14:16), rosbag `2026-12-12_14-16-18`.

## Big picture

What went well. The catch-up rule does on the real Hand, pump and forwarder what the twin said it would. A Setpoint frame 30 ms late, followed at once by its successor, costs nothing: the stroke runs to its peak. The same lateness with the frame skipped stops the stream. At 40 and 50 ms both rules stop, and a stop is never worse with catch-up: no latch, no Fault, and every cell re-armed without CLEAR_ERRORS. In nine cells the forwarder merged the pair into one frame, with the same result.

What did not. Two launches were lost to a CAN_BUS_DOWN latch. The robot loom was swapped for the bench Hand without a bridge reboot, the bridge still counted six Legs, and it refused every Hand move. Both sheets told the operator to power-cycle the bridge, which cannot be done without power-cycling the Jetson; memory already said so and the sheet author (this Session) missed it. The owner cleared it by flashing the same image again. The first sheet was deleted at the owner's request. The probe also printed FAIL on a comparison that does not measure what it names (see Discussion).

What it means. The bench question that gated the robot flight is answered: the catch-up pattern is no worse than a skip and tolerates 10 ms more lateness. The twin is a fair predictor of stop or clean at this depth.

Next. FEAT-79 is clear to fly on the robot (PWAY-12). The owner still has to choose which branch it flies: `offline/emit-catch-up`, or `offline/emitter-core`, which adds the EmitterCore extraction and the exact apply-time check. BUG-215 (the probe measure) and FEAT-81 (a bridge reboot without a flash) are filed.

## Discussion

The probe's verdict line "no catch-up cell worse than its skip cell" failed on six cells by `hand_step_rev`, and the first reading of that was a larger Hand step under catch-up. That reading is withdrawn. The column is the largest difference between consecutive `/hand_telemetry` position samples near the pair, and it reads 0.72 rev on a clean stroke with no late frame at all. From the rosbag: the measured position advances about 0.36 rev per update at 40 rev/s, 10.5 percent of cruise samples carry two updates, and the measured velocity stays smooth at 38 to 41 rev/s. The column also marks catch-up as worse wherever catch-up finished the stroke and skip stopped short.

Re-measured from the bag on the 15 unstopped cells: peak Hand speed 40.3 to 41.1 rev/s on catch-up against 40.6 to 41.1 on the three clean skip strokes, and identical stroke timing at 10 ms resolution. One weak signal is left open: plateau Hand current 3.3 to 5.8 A on catch-up cells against 3.1 to 3.8 A clean (gap 0 mean 5.0 A, gap 3 mean 3.9 A). There is one clean reference per phase and no repeat, so there is no scatter to judge it against. Anything shorter than about 20 ms is invisible at 100 Hz. The pair time used for the window was inferred from the STOP rows, not logged.

The criterion's step clause could therefore not be judged. The derived verdict was inconclusive on that clause alone, and the owner confirmed pass, dropping the clause.

The latch: the 14:02 and 14:12 launches both show the Guard latching CAN_BUS_DOWN ("leg 0 silent 2050 ms, trip #1 since boot") with the six Leg drives still listed from before the swap. The 14:16 launch, after the flash at 14:15, shows no Leg and a Hand move arriving. The bridge firmware on the branch is identical to main, and the launch read can-bridge v56.

## Verification

- 2026-12-12, `python tools/probes/fw54_bench_stall.py --top-stop 10.40 --pattern both --pair-gap-ms 0,3` on the bench Hand: 36 of 36 cells ran; probe exit 1 on the step line discussed above; the four safety lines PASS.
- 2026-12-12, bag re-measure of rosbag `2026-12-12_14-16-18`: 36 strokes matched to the 36 CSV rows; the probe's own values reproduced in 34 of 36 cells.
- Not verified: the cause of the two-update samples; whether the plateau current difference is real.

## Estimates

No Pattern was flown. Sheet `2026-12-12-bench-hand-2`: 1 launch recorded, 13 min wall time against 60 min hand-written and 20 min data-based.
