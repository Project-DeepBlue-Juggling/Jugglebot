---
id: FEAT-80
kind: feature
title: 'Bench Hand: a late Setpoint frame followed at once by its successor (the catch-up pattern) against a skipped frame'
status: complete
created: '2026-12-11'
updated: '2026-12-12T03:36:00Z'
owners: []
priority: high
effort: s
hardware: bench-hand
owner: hands
radius: subsystem
area: skill-stack
blocked_by: []
links:
- plans/active/emitter-process.md
- logbook/2026-12-12-sitting-debrief.md
parent: stream-delivery-no-attempt-lost-to-a-host-delay
filed_by: claude
---

FEAT-79 flies the emit_catch_up rule on the robot: after an emitter overrun the newest overdue grid frame is sent at once, stamped on its own grid time, then the loop is back on the grid. The one part no test can show is what the real Hand, pump and forwarder do with that pair. This Item reproduces the send pattern from the bench probe's publisher and compares it with the shipped rule, a frame that is never sent.

## What the bench shows, and what it cannot

- The probe `tools/probes/fw54_bench_stall.py` (extended in commit 2e9ad8c4 on `offline/emit-catch-up`; probe and its test only; `--pattern {skip,catchup,both}`) is the Setpoint publisher on :5557 (launch `bench_stream_probe:=true`, no `trajectory_node`), so it sends the late frame and its successor itself. The forwarder stall (`fault_delay`) is not used: it delays the forwarder and always yields one newest frame.
- Shows: real firmware, pump and forwarder reacting to the pair at 3 Knots / 3 committed (the config depth the robot flies): STOP_EVENTs, fault_state, max_dev_value, the Hand step at the pair, re-arm.
- Shows per cell whether the forwarder's newest-only drain coalesced the pair (`fwd_drops_total` delta). The firmware's own receive count is not read, so "both frames reached it" is inferred from "none coalesced".
- Cannot show: the emitter's own floor-to-grid logic and step backstop (covered by the twin, `stall_chain_probe.emitter_schedule`, and the unit tests), the Legs, or the real emitter's pair gap (FEAT-79's tick instruments measure that).

## Twin prediction for the 36 cells (dry-run, 3/3, top stop 6.0)

- Skip (the late frame k never sent, the successor on its own grid time): 20 ms clean in all three phases; 30, 40 and 50 ms STOP in all three phases.
- Catch-up, gap 0 and 3 ms: 20 and 30 ms clean in all three phases; 40 and 50 ms STOP in all three phases.
- Commanded step per Knot, rev: 1.00 to 1.09 everywhere, except catch-up at peak-up/40 ms/gap 0 (1.152 against skip 1.090) and down/40 ms (1.042 against 1.001), cells where both rules STOP. No latch and no Fault predicted in any cell.
- Skip here means the late frame is not sent at all (harsher than the shipped rule's own late send); it is the owner's definition for this comparison.

## Sitting

- setup: bridge-cycled, armed
- why: Show on the bench Hand at 3 Knots / 3 committed that a late Setpoint frame followed at once by its successor (the catch-up pattern) does no worse than a skipped frame, before FEAT-79 flies it on the robot.
- do:
  - Check out branch `offline/emit-catch-up`, run `python config/generate_config.py` and `cd ros_ws && colcon build --packages-select jugglebot_interfaces jugglebot`. 
  - The board must be on the production FW 56 / PROTOCOL 15 image (never the bench-sysid image on the robot). Launch with `bench_stream_probe:=true stream_forwarder_fault_injection:=bench-only-i-understand` (the probe's preflight needs the flag; no stall is injected).
  - Home the bench Hand and measure the top stop T by hand first (`bench_hand_frame_bench.py status` and `home`); every `--top-stop` below is that reading, never a remembered value. The bench stroke is shorter than the robot's.
  - Run `python tools/probes/fw54_bench_stall.py --dry-run --top-stop T --pattern both` and compare its table with the twin predictions above, then `python tools/probes/fw54_bench_stall.py --validate-only --top-stop T --pattern both`; it prints the frame depth 3/3 and refuses unless the firmware reports rig_bench=1.
  - Run the grid: `python tools/probes/fw54_bench_stall.py --top-stop T --pattern both --pair-gap-ms 0,3 | tee temp/logs/catchup_bench.txt` (36 cells: skip 3 phases x 20, 30, 40, 50 ms, then catch-up the same with gaps 0 and 3 ms; peak-up, slow-top and down).
  - Stop at once on a MAX_DEVIATION latch, Hand current above the cap, a HIJACK row or a stop ending past the stroke clip, and never retry blind. Afterwards leave the board on the production image.
- pass: in every catch-up cell the twin predicts clean (20 and 30 ms): no STOP_EVENT, no MAX_DEVIATION latch, no Fault, and a Hand step at the pair no larger than the same cell's skip pattern shows; no catch-up cell worse than its skip cell (STOP, latch, Fault or a larger step); every cell re-arms by disarm and re-arm alone.
- record: the probe CSV and verdict under temp/probes (columns pattern, depth, pair_gap_ms, stop, fault_state, latch_dev_rev, hand_step_rev, fwd_coalesced, both_forwarded, rearm_ok); STOP_EVENT lines per cell; the measured top stop T; the twin row beside each cell; the cells where the pair was coalesced (gap 0 expected) and the 40 and 50 ms cells as data, the twin predicting a STOP for both rules there.
- branch: offline/emit-catch-up
- minutes: 60

## Sitting result (2026-12-12 14:33)

- verdict: pass
- notes (split into bullets):
  - Here's the result: " FW 56 bench stall verdict (bench, 36 of 36 planned cells, pattern both, depth 3/3): FAIL PASS every one of the 36 planned cells ran OK and its stroke ran (no ABORT, HIJACK,
  - NO-STALL or missing cell) PASS no stall STOP for D <= 120 ms at any phase with the plan unchanged PASS no MAX_DEVIATION latch and no Fault in ANY cell PASS recovery by disarm and re-arm alone (no CLEAR_ERRORS) in every cell FAIL no catch-up cell worse than its skip cell (STOP, latch, Fault, twin_bad, Hand step at the pair) <- peak-up/D30/gap0.0 hand step 0.720 vs skip 0.716 rev;
  - peak-up/D30/gap3.0 hand step 0.722 vs skip 0.716 rev; peak-up/D40/gap0.0 hand step 0.721 vs skip 0.467 rev; peak-up/D40/gap3.0 hand step 0.721 vs skip 0.467 rev; peak-up/D50/gap3.0 hand step 0.716 vs skip 0.704 rev; slow-top/D20/gap3.0 hand step 0.723 vs skip 0.570 rev INFO pair coalesced by the forwarder's newest-only drain (fwd_drops_total delta > 0,
  - so the firmware was sent one frame): 9 of 36 cell(s) with a counter INFO disarm-edge STOPs (non-RESUME, entry after the disarm request: the firmware's lane cover expiring at rest;
  - never counted as a stall STOP): 72 event(s) in 36 of 36 cell(s) INFO RESUME events seen at an arm (entry before the arm request: the previous period's): 70 INFO arm edges that released a hold/stop/pending group (fwd_hold_arm_releases): 0 of 36 cell(s) INFO forwarder holds with NO stall STOP event (a predicted hold; its stroke stops short,
  - so the peak check is waived): none INFO Hand group refusal latch (resume refused after a STOP, cleared by disarm/re-arm; NOT a MAX_DEVIATION latch, not a criterion): 7 cell(s): skip/peak-up/D30/gap; skip/down/D30/gap; skip/down/D40/gap; catchup/peak-up/D50/gap0.0; catchup/peak-up/D50/gap3.0; catchup/down/D40/gap3.0; catchup/down/D50/gap0.0 INFO stall STOPs: 21; took a hold: 21;
  - no hold: none (event->hold max 57.8 ms; on the bench only the forwarder-LIFETIME max, which also covers disarm-edge holds: an upper bound, not a criterion) pattern cells: a STOP is DATA (compared cell by cell above), not a criterion; the stall-grid bound applies to the stall pattern only first stall STOP delay D (ms) per phase / plan change [BUG-182 pass: none at D <= 120 with the plan unchanged;
  - the other cells are data]: max_dev_value 0.0000 rev (bench: FROZEN at a MAX_DEVIATION latch crossing, 0 = none crossed; not a per-cell peak, not comparable with the twin's deviation) -> /home/jetson/Desktop/Jugglebot/temp/probes/fw54_bench_stall_bench_20261212_142150.csv probe exit 1 " (sheet 2026-12-12-bench-hand-2,
  - step 8) [derived: temp/probes/fw54_bench_stall_bench_20261212_142150.csv (36 of 36 cells, top stop 10.40 rev, depth 3/3): catch-up clean at 20 and 30 ms in all 3 phases and both gaps (12 cells, no STOP_EVENT) where skip stops at 30 ms in every phase; both stop at 40 and 50 ms; no MAX_DEVIATION latch, no Fault, every cell re-armed by disarm and re-arm alone;
  - stop or clean matches the twin in 36 of 36 cells. The Hand step clause cannot be judged from hand_step_rev: it reads 0.72 rev on a clean stroke with no late frame (two 0.36 rev telemetry updates landing in one sample), so the probe FAIL line is that artefact.
  - Re-measured from rosbag 2026-12-12_14-16-18: peak Hand speed 40.3 to 41.1 rev/s on the unstopped catch-up cells against 40.6 to 41.1 on the clean skip strokes; plateau current 3.3 to 5.8 A against 3.1 to 3.8 A with one reference stroke per phase and no repeats, so not decidable.
  - Derived inconclusive on the Hand step clause; the owner flipped it to pass at the confirmation (the clause is dropped as unmeasurable with this probe).]

## Progress

- 2026-12-12: Passed at the Sitting of 2026-12-12 (sheet 2026-12-12-bench-hand-2): catch-up clean at 20 and 30 ms in all 12 cells where skip stops at 30 ms; no latch, no Fault, every cell re-armed; stop or clean matched the twin in 36 of 36 cells. The Hand step clause was dropped by the owner as unmeasurable with the probe. Branch offline/emit-catch-up stays held for FEAT-79.
