---
id: FEAT-73
kind: feature
title: Bench-validate FW 54 with injected delivery stalls on the bench Hand
status: inbox
created: '2026-11-29'
updated: '2026-11-29T09:14:31Z'
owners: []
priority: high
effort: m
hardware: bench-hand
owner: hands
radius: subsystem
area: firmware
blocked_by: []
links:
- plans/active/stream-delivery-contract.md
parent: stream-delivery-no-attempt-lost-to-a-host-delay
filed_by: claude
night_skip: sitting
night_skip_on: '2026-12-01'
night_skip_note: 'Bench Hand only: FW 54 with injected stalls needs the bench rig; its Sitting section is written.'
---

Plan `plans/active/stream-delivery-contract.md`, phase PS6. FW 54 / PROTOCOL 15 lets a Setpoint frame carry 7 Knots with 4 committed, so the firmware rides through a late frame, and it reports a STOP at once so the stream forwarder holds the stopped group.

Offline, on the twin and the host-compiled firmware, no delivery delay up to 66 ms stops the Hand and no stall of 60 to 240 ms latches the Guard. This bench run confirms both on the real board before the robot flies it.

Everything is on the held branch `offline/stall-fw54-int` (on origin since 2026-11-29); the runbook is `tests/hardware/session_fw54_bench_b1.md` on that branch.

## Sitting

- setup: bridge-cycled, armed
- why: Confirm on the bench Hand that FW 56 (the stall work, formerly called FW 54) rides through a late frame up to the predicted delay and that a longer stall ends in a forwarder hold, never a MAX_DEVIATION latch, before the robot is flashed.
- do:
  - Check out `offline/stall-fw54-int`, set `frame_knots: 7` and `committed_knots: 4`, run `python config/generate_config.py` and rebuild with `cd ros_ws && colcon build --packages-select jugglebot_interfaces jugglebot`.
  - Follow `tests/hardware/session_fw54_bench_b1.md` in order: rows R1 to R5 are the dress rehearsal before power, steps 1 to 4 find the bench Hand top stop and flash FW 56, rows 6 to 9 run the reduced grid and then the full grid.
  - Stop at once on any abort criterion in the runbook: a MAX_DEVIATION latch, Hand current above the cap, or a stop that ends past the stroke clip.
  - Afterwards, roll back to FW 53 and `main` with the runbook rollback steps unless the robot Sitting follows directly.
- pass: no STOP for an injected delay up to 66 ms at any phase; no STOP up to 136 ms at peak upward speed and 140 ms elsewhere with the plan unchanged; in every cell no MAX_DEVIATION latch and no Fault, the hold begins within 25 ms of the STOP event, and the Hand recovers by disarm and re-arm with no CLEAR_ERRORS.
- record: the probe CSV and verdict under temp/probes; the FW 56 identity line; the measured top stop; `fwd_lat_min_ms`, `fwd_lat_p50_ms` and `fwd_lat_max_ms`; the STOP event latency from the `firmware STOP_EVENT` lines; the smallest delay that stopped the Hand at each phase, with and without a plan change.
- minutes: 90
