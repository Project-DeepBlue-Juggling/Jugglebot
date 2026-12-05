---
id: FEAT-73
kind: feature
title: Bench-validate FW 54 with injected delivery stalls on the bench Hand
status: complete
created: '2026-11-29'
updated: '2026-12-05T05:08:32Z'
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
- logbook/2026-12-05b-sitting-debrief.md
parent: stream-delivery-no-attempt-lost-to-a-host-delay
filed_by: claude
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

## Sitting result (2026-12-05 16:07)

- verdict: pass
- notes (split into bullets):
  - Here's the output from 12b: " (venv) jetson:/home/jetson/Desktop/Jugglebot/ (sitting/fw56-bench-r2) $ python tools/probes/fw54_bench_stall.py --top-stop $T | tee ~/Desktop/Jugglebot/temp/logs/fw54_b1_full.txt; echo probe exit ${pipestatus[1]} [15:23:05] stroke: 0.30 -> 9.40 rev (top stop 10.40), peak 40.0 rev/s, accel 800, 1.80 s; phases {'peak-up': 0.57, 'slow-top': 0.763,
  - 'down': 1.068} grid full: 48 cell(s) peak-up D= 30 nochg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 peak-up D= 30 chg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 peak-up D= 50 nochg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 peak-up D= 50 chg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 peak-up D= 66 nochg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 peak-up D= 66 chg OK stop=1
  - RESUME latch=0 fault=0(NONE) rearm=1 peak-up D= 80 nochg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 peak-up D= 80 chg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 peak-up D=100 nochg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 peak-up D=100 chg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 peak-up D=120 nochg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 peak-up D=120 chg OK stop=1
  - RESUME latch=0 fault=0(NONE) rearm=1 peak-up D=140 nochg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 peak-up D=140 chg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 peak-up D=160 nochg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 peak-up D=160 chg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 slow-top D= 30 nochg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 slow-top D= 30 chg OK stop=1
  - RESUME latch=0 fault=0(NONE) rearm=1 slow-top D= 50 nochg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 slow-top D= 50 chg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 slow-top D= 66 nochg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 slow-top D= 66 chg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 slow-top D= 80 nochg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 slow-top D= 80 chg OK
  - stop=1 RESUME latch=0 fault=0(NONE) rearm=1 slow-top D=100 nochg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 slow-top D=100 chg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 slow-top D=120 nochg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 slow-top D=120 chg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 slow-top D=140 nochg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 slow-top D=140 chg
  - OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 slow-top D=160 nochg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 slow-top D=160 chg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 down D= 30 nochg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 down D= 30 chg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 down D= 50 nochg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 down D= 50 chg OK stop=1
  - RESUME latch=0 fault=0(NONE) rearm=1 down D= 66 nochg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 down D= 66 chg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 down D= 80 nochg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 down D= 80 chg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 down D=100 nochg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 down D=100 chg OK stop=1 RESUME latch=0
  - fault=0(NONE) rearm=1 down D=120 nochg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 down D=120 chg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 down D=140 nochg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 down D=140 chg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 down D=160 nochg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1 down D=160 chg OK stop=1 RESUME latch=0 fault=0(NONE) rearm=1
  - FW 56 bench stall verdict (bench, 48 of 48 planned cells): FAIL PASS every one of the 48 planned cells ran OK (no ABORT, NO-STALL or missing cell) FAIL no STOP for D <= 66 ms at any phase <- peak-up/D30/nochg; peak-up/D30/chg; peak-up/D50/nochg; peak-up/D50/chg; peak-up/D66/nochg; peak-up/D66/chg FAIL no STOP for D <= 140 ms with no plan change <- peak-up/D30/nochg; peak-up/D50/nochg;
  - peak-up/D66/nochg; peak-up/D80/nochg; peak-up/D100/nochg; peak-up/D120/nochg PASS no MAX_DEVIATION latch and no FAULT in ANY cell FAIL hold started within one frame period (25 ms) of every STOP event (bench: lifetime-max bound) <- peak-up/D30/nochg; peak-up/D30/chg; peak-up/D50/nochg; peak-up/D50/chg; peak-up/D66/nochg;
  - peak-up/D66/chg PASS recovery by disarm/re-arm alone (no CLEAR_ERRORS) in every cell INFO Hand group refusal latch (resume refused after a STOP, cleared by disarm/re-arm; NOT a MAX_DEVIATION latch, not a criterion): none first STOP delay (ms) per phase / plan change [offline: 98-100 changed,
  - 144-146 unchanged]: peak-up nochg 30 peak-up chg 30 slow-top nochg 30 slow-top chg 30 down nochg 30 down chg 30 max_dev_value 0.0000 rev (bench: FROZEN at a MAX_DEVIATION latch crossing, 0 = none crossed; not a per-cell peak,
  - not comparable with the twin's deviation) -> /home/jetson/Desktop/Jugglebot/temp/probes/fw54_bench_stall_bench_20261205_152756.csv probe exit 1 " 12c: " (venv) jetson:/home/jetson/Desktop/Jugglebot/ (sitting/fw56-bench-r2) $ python3 -c "import sys,rclpy; from diagnostic_msgs.msg import DiagnosticStatus as D; rclpy.init(); n=rclpy.create_node('ls_peek'); m=[];
  - n.create_subscription(D,'/link_status',m.append,10); any(rclpy.spin_once(n,timeout_sec=0.5) or m for _ in range(40)); print({k.key:k.value for k in m[0].values if k.key in sys.argv[1:]} if m else 'NO /link_status message in 20 s (launch not up, or not yet discovered)')" fwd_lat_min_ms fwd_lat_p50_ms fwd_lat_max_ms fault_state {'fault_state': 'NONE', 'fwd_lat_min_ms': '2.8',
  - 'fwd_lat_p50_ms': '2.9', 'fwd_lat_max_ms': '2.9'} " and 12d: " (venv) jetson:/home/jetson/Desktop/Jugglebot/ (sitting/fw56-bench-r2) $ grep -n "firmware STOP_EVENT" ~/Desktop/Jugglebot/temp/logs/launch_2026-12-05_r2_2.log | tail -5 [15:28:39] 1183:15:27:54.358 teensy WARN firmware STOP_EVENT #329 Legs C2_STOP: entry 1796444874.278741, final [0.000 0.000 0.000 0.000 0.000 0.000] rev, latched 0,
  - event->forwarder 7.2 ms 1184:15:27:54.361 teensy WARN firmware STOP_EVENT #330 Legs RESUME: entry 1796444874.278741, final [0.000 0.000 0.000 0.000 0.000 0.000] rev, latched 0, event->forwarder 1.8 ms 1185:15:27:54.364 teensy WARN firmware STOP_EVENT #331 Hand RESUME: entry 1796444874.268741, final [2.376] rev, latched 0,
  - event->forwarder 2.4 ms 1192:15:27:56.051 teensy WARN firmware STOP_EVENT #332 Hand C2_STOP: entry 1796444876.018740, final [2.376] rev, latched 0, event->forwarder 2.5 ms 1193:15:27:56.056 teensy WARN firmware STOP_EVENT #333 Legs C2_STOP: entry 1796444876.028741, final [0.000 0.000 0.000 0.000 0.000 0.000] rev, latched 0, event->forwarder 2.4 ms " (sheet 2026-12-05-bench-hand,
  - step 12) [derived: Owner flipped the derived fail to pass on 2026-12-05: the firmware behaved as designed.
  - Derived from the firmware STOP_EVENT lines in ~/.ros/log/2026-12-05-15-18-02-586814-jetson-1820044/launch.log and the bag 2026-12-05_15-18-02 (full grid, 48 cells): no stall STOP at any D up to 120 ms; first stall STOP at 140 ms (peak-up, down) and 160 ms (slow-top, plan unchanged), as the twin predicted; no MAX_DEVIATION latch, no Fault; hold within 9.7 ms.
  - Recorded discrepancy against the literal text: down/D140/nochg STOPs (the 140 ms bound sits 3 ms outside the 170 ms cover), and after 3 of 70 disarms the host forwarder kept a stale stop and the re-arm slewed the Hand 0.30 to 2.376 rev (a host defect, filed separately). The probe's own stop column and its 30 ms first-STOP table are a counting artefact.]

## Progress

- 2026-12-03: 2026-12-03: the stall work is merged over FW 55 on branch offline/stall-fw56-int (tip c86f26fb); it now builds FW 56, protocol 15, and the bench probe expects 56. Use that branch, not offline/stall-fw54-int. Full gate on it 2026-12-03: 12797 passed, 54 skipped, 1 xfailed; serial 18 passed. Not flashed; the bench verdict is still open, and the bench run should include a Stow.
- 2026-12-05: Probe fixed and rehearsed against the real bridge node on branch sitting/fw56-bench-r2. Main grid capped at 160 ms, with a 200 and 240 ms stale tail flown last (owner, 2026-12-05). Still needed: reduced grid, full grid, tail.
- 2026-12-05: Flown at the bench Sitting of 2026-12-05, verdict unresolved: no bench cell ran. FW 56 was flashed, identified and rolled back to FW 55; top stop measured 10.45 rev. The probe's arm was refused three times, because it stopped streaming inside the arm call.
- 2026-12-05: Probe fix gated on the code line: branch offline/stall-fw56-int-r2 (b63044f0), 2026-12-05, flock /tmp/jugglebot-tests.lock ./run_tests.sh --full: 12811 passed in 1023 s, 18 serial passed. Use that branch for the code and sitting/fw56-bench-r2 (1d756dfc) for the bench build; new sheet 2026-12-05-bench-hand.
- 2026-12-05: Passed at the Sitting of 2026-12-05 (owner flip): the firmware rode through every stall up to 120 ms, stopped first at 140 or 160 ms as the twin predicted, with no latch and no Fault. Against the literal text, down D140 stopped and a host hold defect broke three re-arms; that defect is filed on its own.
