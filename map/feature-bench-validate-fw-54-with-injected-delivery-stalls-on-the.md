---
id: FEAT-73
kind: feature
title: Bench-validate FW 54 with injected delivery stalls on the bench Hand
status: in_progress
created: '2026-11-29'
updated: '2026-12-05T03:48:00Z'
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
- logbook/2026-12-05-sitting-debrief.md
parent: stream-delivery-no-attempt-lost-to-a-host-delay
filed_by: claude
night_skip: sitting
night_skip_on: '2026-12-01'
night_skip_note: 'Bench Hand only: FW 54 with injected stalls needs the bench rig; its Sitting section is written.'
---

Plan `plans/active/stream-delivery-contract.md`, phase PS6. FW 54 / PROTOCOL 15 lets a Setpoint frame carry 7 Knots with 4 committed, so the firmware rides through a late frame, and it reports a STOP at once so the stream forwarder holds the stopped group.

Offline, on the twin and the host-compiled firmware, no delivery delay up to 66 ms stops the Hand and no stall of 60 to 240 ms latches the Guard. This bench run confirms both on the real board before the robot flies it.

Everything is on the held branch `offline/stall-fw56-int` (the stall work merged over FW 55 on 2026-12-03, where the image was renumbered FW 56; the older `offline/stall-fw54-int` is superseded); the runbook is `tests/hardware/session_fw54_bench_b1.md` on that branch.

## Sitting

- setup: bridge-cycled, armed
- why: Confirm on the bench Hand that FW 56 (the stall work, called FW 54 before 2026-12-03) rides through a late frame up to the predicted delay and that a longer stall ends in a forwarder hold, never a MAX_DEVIATION latch, before the robot is flashed.
- do:
  - On `main` first, launch down, read the identity on the board with the runbook's section 0 item 2 command (a BridgeIdentity one-liner; never `tools/teensy_link_bridge.py --duration 15`, which does not print it): it must read fw_version=55, protocol_version=14. Do this BEFORE the checkout, because the protocol 15 host cannot decode a protocol 14 board. Anything else: stop.
  - Then check out `sitting/fw56-bench-r2` (the stall work on FW 56 / protocol 15 with the fixed probe; held, not on main), run `python config/generate_config.py` (the branch already carries `frame_knots: 7`, `committed_knots: 4`) and `cd ros_ws && colcon build --packages-select jugglebot_interfaces jugglebot`.
  - Home the bench Hand and measure the top stop T by hand first (runbook section 0 items 6 to 8, `bench_hand_frame_bench.py status` and `home`); every `--top-stop` below is that reading, never a remembered value.
  - Follow `tests/hardware/session_fw54_bench_b1.md` in order. Rows R1 and R2 are the offline dress rehearsal (R1 is the twin at your T: its expected FAIL of criterion 2 is quoted there); step 3 flashes FW 56, then R3 to R5 and bring-up step 4 confirm identity 56 / protocol 15 with the runbook's `/link_status` peek (not `ros2 topic echo | head`).
  - Then rows 6 and 7, row 8 (reduced grid, 20 cells), row 9 (full grid, 48 cells, the verdict), all with D up to 160 ms. If a D = 160 cell faults SETPOINT_STALE, that is the known 25 ms margin to the 250 ms bound: record it and report, do not retry blind.
  - Last, row 10, the stale tail (D = 200 then 240): it EXPECTS a SETPOINT_STALE E-stop and stops at the first fault; recover as the runbook says before the second cell. The tail is data and is not part of the pass criterion.
  - Stop at once on any abort criterion in the runbook: a MAX_DEVIATION latch, Hand current above the cap, or a stop that ends past the stroke clip. The bench rig has only the Hand, so no return to Stow is possible here; the Stow current limit stays unflown until the robot Sitting.
  - Afterwards, roll back to FW 55 and `main` with the runbook rollback steps (the identity command must read fw_version=55, protocol_version=14) unless the robot Sitting follows directly.
- pass: no STOP for an injected delay up to 66 ms at any phase; no STOP up to 136 ms at peak upward speed and 140 ms elsewhere with the plan unchanged; in every cell no MAX_DEVIATION latch and no Fault, the hold begins within 25 ms of the STOP event, and the Hand recovers by disarm and re-arm with no CLEAR_ERRORS.
- record: the probe CSV and verdict under temp/probes; the FW 56 identity line; the measured top stop T; the reduced and full verdict pages (exit codes, any ABORT or NO-STALL row); the stale tail files and whether each tail cell was STALE-EXPECTED or NO-STALE; `fwd_lat_min_ms`, `fwd_lat_p50_ms` and `fwd_lat_max_ms`; the STOP event latency from the `firmware STOP_EVENT` lines; the smallest delay that stopped the Hand at each phase, with and without a plan change.
- minutes: 90

## Sitting result (2026-12-04)

- verdict: inconclusive
- notes: (sheet 2026-12-04-bench-hand, step 12) [derived: Step 12 was skipped and not flown. The reduced grid (step 11) aborted at its first cell three times, arm refused (no setpoint frame on :5557 within 0.5 s): temp/probes/fw54_bench_stall_bench_20261205_114914.csv, _114956.csv, _115002.csv; launch log ~/.ros/log/2026-12-05-11-45-34-587965-jetson-1411522/launch.log lines 321, 369, 379. No bench cell ran.]

## Progress

- 2026-12-03: 2026-12-03: the stall work is merged over FW 55 on branch offline/stall-fw56-int (tip c86f26fb); it now builds FW 56, protocol 15, and the bench probe expects 56. Use that branch, not offline/stall-fw54-int. Full gate on it 2026-12-03: 12797 passed, 54 skipped, 1 xfailed; serial 18 passed. Not flashed; the bench verdict is still open, and the bench run should include a Stow.
- 2026-12-05: Probe fixed and rehearsed against the real bridge node on branch sitting/fw56-bench-r2. Main grid capped at 160 ms, with a 200 and 240 ms stale tail flown last (owner, 2026-12-05). Still needed: reduced grid, full grid, tail.
- 2026-12-05: Flown at the bench Sitting of 2026-12-05, verdict unresolved: no bench cell ran. FW 56 was flashed, identified and rolled back to FW 55; top stop measured 10.45 rev. The probe's arm was refused three times, because it stopped streaming inside the arm call.
- 2026-12-05: Probe fix gated on the code line: branch offline/stall-fw56-int-r2 (b63044f0), 2026-12-05, flock /tmp/jugglebot-tests.lock ./run_tests.sh --full: 12811 passed in 1023 s, 18 serial passed. Use that branch for the code and sitting/fw56-bench-r2 (1d756dfc) for the bench build; new sheet 2026-12-05-bench-hand.
