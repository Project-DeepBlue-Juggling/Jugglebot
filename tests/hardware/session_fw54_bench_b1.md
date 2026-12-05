# FW 56 bench B1 (the stall work, called FW 54 before 2026-12-03) — flash the bridge, stall the Hand stream on the BENCH rig, read the verdict

FW 56 / PROTOCOL 15: each 40 Hz Setpoint frame carries 7 Knots (25 ms apart), 4 committed, so the
firmware rides through a late frame; a frame too late still stops the Hand, the firmware sends a
STOP_EVENT and the stream forwarder (`stream_forwarder:=true`) holds the stopped group so the Hand
MAX_DEVIATION guard (2.5 rev) cannot latch. Offline numbers (twin + host-compiled firmware): no STOP
to a predicted 68 ms for any install timing, to 143 ms with the plan unchanged (first stops 98-100 ms
changed, 144-146 ms unchanged), worst guard deviation 0.24 rev with the hold. **This sitting makes the
bench confirm them before the robot flies FW 56.** Entry:
`logbook/2026-11-29-fw54-deep-frames-stop-event-and-forwarder-hold.md`. The branch is held (main's host
expects FW 55 / PROTOCOL 14 since 2026-12-03, this branch's host FW 56 / 15): host and firmware change together.

**Standing rules.** One bridge board serves the bench AND the robot: the bench is the ONLY rig this
sheet touches; never flash the bench-sysid firmware to the robot; the bench Hand has a SHORTER stroke
than the robot's with the same current cap, and `stroke_cut` knows only the production clip, so the
top stop is found FIRST (row 1); never Home with a Platform posed (the bench has none; if the robot is
on the bridge, Stow to Idle first). Tell the owner at the start: if your physical intuition disagrees
with this framing, that is load-bearing signal, say so.

## 0. Prerequisites (before anything is powered, in this order)

**Order matters twice.** The pre-flash identity read (item 2) runs from MAIN's tree before any checkout of this
branch: this branch's host is PROTOCOL 15 and cannot decode a PROTOCOL 14 board (`decode_frame` rejects every
frame of a different protocol version, the identity frame included), so a read taken after the checkout shows a
dark link, never the version. And the top stop (item 8) is measured before ANY `--top-stop` command below,
the dry-run included: T is the operator's own reading from this sitting, never a remembered value (10.45 and 6.0
below are worked examples only).

1. `bash -c 'source tools/lib/live_session.sh && live_session; echo rc=$?'` (in `~/Desktop/Jugglebot`) is `rc=1`: no live session.
2. **On `main`, launch DOWN, nothing else on the UDP link**, `cd ~/Desktop/Jugglebot && git status -sb` shows `## main...origin/main` clean, then read the image on the board:
   `source ~/Desktop/PDJ_venv/venv/bin/activate && python -c "import time; from teensy_link.client import TeensyLinkClient; from teensy_link import protocol as p; r=[]; c=TeensyLinkClient(); c.start(); c.subscribe(int(p.MsgType.BRIDGE_IDENTITY), lambda t,s,pl,a: r.append(p.BridgeIdentity.unpack(pl))); time.sleep(4); c.stop(); print('BridgeIdentity fw_version=%d protocol_version=%d' % (r[-1].fw_version, r[-1].protocol_version) if r else 'NO BridgeIdentity decoded in 4 s: board dark, launch still up, or a protocol skew')"`
   Expect `BridgeIdentity fw_version=55 protocol_version=14` (main's Stow-current-limit image, flashed 2026-12-03, not FW 53). Anything else, including the NO line: stop and ask the owner. (`tools/teensy_link_bridge.py --duration 15` is NOT this check: in daemon mode it never prints the identity, only a `[summary]` counter line.)
3. Only now check out this branch (`sitting/fw56-bench-r2`): `git status -sb` clean in its checkout.
4. `python config/generate_config.py` with `frame_knots: 7` and `committed_knots: 4` in
   `config/hardware_config.yaml` (defaults are 3 / 3; the branch already carries them), `git status -sb` shows no modified file afterwards.
5. `cd ros_ws && colcon build --packages-select jugglebot_interfaces jugglebot && source install/setup.zsh`
   (inside `bash -c` use `setup.bash`). The fault hook adds NO interface: `/fwd_fault_delay` is a
   `jugglebot_interfaces/srv/SetFloat`, `data` = delay in ms (<= 300).
6. Power the bench Hand (ODrive USB to the Jetson through the isolator, launch DOWN, Cup empty, E-stop button in hand) and read it: `python tests/hardware/bench_hand_frame_bench.py status` (one line, state 1 IDLE, err 0x0; the position is `pos`, in rev).
7. HOME it: `python tests/hardware/bench_hand_frame_bench.py home` (drives DOWN at 3 rev/s, stops on the bottom stop, sets the reference, ends IDLE; E-stop if it moves up). `status` then reads about -0.10 rev. Home again after ANY drive restart.
8. **Measure the TOP STOP, `T`**: Hand IDLE after the home, slide the carriage up to the top stop by hand, hold it there and run `python tests/hardware/bench_hand_frame_bench.py status`; the `pos` is `T` rev. Record it. The bench span is shorter than the robot's 10.81 rev. Use this `T` for every `--top-stop` in this sheet.

## 1. Dress rehearsal (R1 and R2 offline; R3 to R5 need the FW 56 image, so run them AFTER flash step 3 below)

| # | Row | Command | Pass |
|---|---|---|---|
| R1 | The whole procedure on the twin, at YOUR measured `T` | `source ~/Desktop/PDJ_venv/venv/bin/activate && python tools/probes/fw54_bench_stall.py --dry-run --top-stop T --grid reduced`, then the same without `--grid` (the full grid) | Wire check `-> ok`; table in `temp/probes/fw54_bench_stall_dryrun_*.csv/.txt`; exit 1 is EXPECTED (see below). **Expected at T = 10.45** (twin, 7/4, hold on, run 2026-12-05; `20 of 20` cells reduced, `48 of 48` full): the verdict header says FAIL, and exactly ONE criterion line FAILs, `no STOP for D <= 140 ms with no plan change`, naming `peak-up/D140/nochg` (reduced) or `peak-up/D140/nochg; down/D140/nochg` (full). These six lines must read PASS: every planned cell ran OK; no STOP for D <= 66 ms; no MAX_DEVIATION latch and no FAULT in any cell; hold within one frame period of every STOP event; recovery by disarm/re-arm alone. First-STOP table (ms, nochg / chg): peak-up 140 / 140, slow-top 160 / 140 (full adds down 140 / 140); worst twin deviation 0.524 rev (guard 2.5). The INFO line `Hand group refusal latch` lists 4 cells (reduced) or 8 cells (full), all D140 or D160, which is not a MAX_DEVIATION latch and not a criterion. At your own T the cells and numbers may move by one grid step; the SHAPE must hold. **Stop condition:** any other criterion line FAILs, criterion 2 names a cell with D < 140 or a phase other than peak-up and down, any cell is not OK, any MAX_DEVIATION latch or FAULT appears, or the INFO line lists a cell below D = 140: stop and ask the owner. |
| R2 | The gating tests | `pytest tests/ros/test_teensy_bridge_node_fault_injection.py tests/motion/test_fw54_bench_stall_probe.py tests/teensy_link/test_stream_forwarder.py tests/teensy_link/test_stream_forwarder_hold.py -q` | All pass. |
| R3 | Injection REFUSED without the marker | `ros2 launch jugglebot jugglebot_launch.py stream_forwarder:=true stream_forwarder_fault_injection:=true` | The bridge node exits at startup with `stream_forwarder_fault_injection='true' REFUSED`. |
| R4 | Injection off by default | `ros2 launch jugglebot jugglebot_launch.py stream_forwarder:=true`, then (after 10 s) `ros2 service list \| grep -c fwd_fault` and the `/link_status` peek above | The count prints 0 (no `/fwd_fault_delay`); the peek shows `fwd_fault_injection` `'0'` and `bridge_fw_version` `'56 (proto 15)'` (the branch build is on the board only after step 3 below: before the flash, expect the NO line or a dark link, and run R4 after it). |
| R5 | Validate-only against the live bridge (launch UP, bench board powered, motor power OFF) | `ros2 launch jugglebot jugglebot_launch.py stream_forwarder:=true stream_forwarder_fault_injection:=bench-only-i-understand bench_stream_probe:=true`, then `python tools/probes/fw54_bench_stall.py --validate-only --top-stop T` (your measured T) | Prints the stroke and `validate-only: all preflight checks pass`; any refusal (FW identity, `fwd_fault_injection`, `rig_bench`, `fault_state`, no event socket, `:5557` already bound) is listed ALL AT ONCE. A rung that has not passed R5 on the loaded Jetson (bag recording, GUI up) is not on the sheet. |

Rule for criterion 2: the bound is `--unchanged-bound-ms` (default 140). If the bench shows a STOP only
at a cell the R1 table also shows a STOP, that is the prediction confirmed, not a defect; any STOP the
R1 table does not predict is a FAIL.

**The `/link_status` peek (used by R4, R5 and bring-up step 4).** Do NOT use `ros2 topic echo /link_status | head`
or `| grep`: one message is 138 keys (about 280 lines), `head` closes the pipe mid-message (`BrokenPipeError`) and a
`timeout`-killed pipeline loses grep's buffered output. This prints only the wanted keys of the first message, and
waits up to 20 s because Foxy discovery of a freshly started node takes several seconds (launch up for 10 s first).
Run it in the shell where the workspace is sourced, with the venv active:

```
python3 -c "import sys,rclpy; from diagnostic_msgs.msg import DiagnosticStatus as D; rclpy.init(); n=rclpy.create_node('ls_peek'); m=[]; n.create_subscription(D,'/link_status',m.append,10); any(rclpy.spin_once(n,timeout_sec=0.5) or m for _ in range(40)); print({k.key:k.value for k in m[0].values if k.key in sys.argv[1:]} if m else 'NO /link_status message in 20 s (launch not up, or not yet discovered)')" fwd_fault_injection bridge_fw_version rig_bench stream_forwarder fwd_event_socket fault_state
```

It prints one dict, for example `{'bridge_fw_version': '56 (proto 15)', 'rig_bench': '1', 'fwd_fault_injection': '1', 'stream_forwarder': '1', 'fwd_event_socket': '1', 'fault_state': 'NONE'}`
(the order varies; `stream_forwarder` is absent when the forwarder is off). A line starting `NO /link_status` means no
message arrived in 20 s (launch not up, or another `ROS_DOMAIN_ID`): wait and run it again before concluding anything.
Offline check (2026-12-05): the same command against a stand-in publisher printed the dict in 0.4 s and, with none, the NO line after 20 s.

## 2. Flash and bring-up (launch DOWN, nothing else on the UDP link)

| # | Step | Receipt |
|---|---|---|
| 0 | Done in section 0: the Hand is homed (item 7) and `T` is measured (item 8). Re-home after ANY drive restart: a restart loses the reference and latches the bridge CAN_BUS_DOWN, which the flash below clears. | `/hand_move_to` has no homed gate, so the home is the only thing that makes 0.30 rev mean 0.30 rev. |
| 2 | Done in section 0: the pre-flash image was read from main's tree (item 2) and was `fw_version=55 protocol_version=14`. Now, launch DOWN: `cd ~/Desktop/Jugglebot/ros_ws/src/jugglebot/Teensy_code_canbridge` (this branch's checkout, `git status -sb` clean). | The item 2 line. Anything else: stop and ask. |
| 3 | `pio run -e teensy41 -t upload` (bare, no compound line; the only USB Teensy is the bridge; NEVER the bench-sysid image) | Upload completes. |
| 4 | `ros2 launch jugglebot jugglebot_launch.py stream_forwarder:=true stream_forwarder_fault_injection:=bench-only-i-understand bench_stream_probe:=true` (motor power OFF); after 10 s run the `/link_status` peek (section 1) | The peek prints `bridge_fw_version` `'56 (proto 15)'`, `rig_bench` `'1'`, `fwd_fault_injection` `'1'`, `stream_forwarder` `'1'`, `fwd_event_socket` `'1'`, `fault_state` `'NONE'`; the launch log shows `BRIDGE_FW_CHECK: OK` and a fresh WARN `FAULT INJECTION ARMED`. |

## 3. Bench rows (motor power ON, `rig_bench: 1`, Hand homed by step 0)

Nothing needs STANDBY here. Row 6's `/hand_move_to` runs the firmware's own activate ladder for the
Hand and leaves it in Closed-loop at the target; the probe then arms and disarms the Setpoint output
itself (`/set_setpoint_output`), and the bridge's arm check does not consult the orchestrator mode.

Console captured to `temp/logs/` for the whole run; launch UP with the bag recording. Probe outputs
land in `temp/probes/`. The probe owns `:5557`. trajectory_node binds that
port at startup in every mode, so the launch carries `bench_stream_probe:=true`, which starts neither
trajectory_node nor skill_node; the probe's preflight trial-binds the port and refuses otherwise.
BENCH ONLY: with that argument nothing on the host plans or streams.

| # | Row | Command | Pass |
|---|---|---|---|
| 6 | Park at the stroke start | `ros2 service call /hand_move_to jugglebot_interfaces/srv/SetFloat "{data: 0.3}"` | Hand reads 0.30 +- 0.02 rev, disarmed. |
| 7 | Validate-only, powered | `python tools/probes/fw54_bench_stall.py --validate-only --top-stop T` | As R5. |
| 8 | Reduced grid first (20 cells: peak-up and slow-top x D 30, 66, 100, 140, 160 ms x plan change no/yes; about 2-2.5 min) | `python tools/probes/fw54_bench_stall.py --top-stop T --grid reduced \| tee temp/logs/fw54_b1_reduced.txt` | The header reads `(bench, 20 of 20 planned cells)`. Exit 0, or exit 1 with ONLY criterion 2 failing on the cell(s) the R1 table predicted (at T = 10.45: `peak-up/D140/nochg`). Exit 2 = a cell was ABORT or NO-STALL (see below): stop. |
| 9 | Full grid, the FEAT-73 verdict (48 cells: 3 phases x 8 delays 30, 50, 66, 80, 100, 120, 140, 160 ms x plan change no/yes; D <= 160 ms; about 5-5.5 min) | `python tools/probes/fw54_bench_stall.py --top-stop T \| tee temp/logs/fw54_b1_full.txt` | The header reads `(bench, 48 of 48 planned cells)`. Exit 0, or only the criterion-2 cell(s) the R1 table predicted. |
| 10 | Stale tail, LAST (after the full grid; only on request; it is DATA, not part of the verdict: 2 cells, peak-up D = 200 then 240, no plan change; about 8 s per invocation) | `python tools/probes/fw54_bench_stall.py --top-stop T --grid stale-tail \| tee temp/logs/fw54_b1_tail.txt`; after the recovery below, the second cell: `python tools/probes/fw54_bench_stall.py --top-stop T --grid stale-tail --tail-cell 2 \| tee temp/logs/fw54_b1_tail2.txt` | EXPECTS the firmware SETPOINT_STALE E-stop (250 ms; wire gap about D + 65 ms). A faulted cell prints `STALE-EXPECTED`; the page reads `(bench-stale-tail, 1 of 2 planned cells): PASS` and `first stale fault: peak-up/D200/nochg`. A clean cell is `NO-STALE` (the firmware rode it out: record it, run the next cell). Any other fault (not SETPOINT_STALE, or a MAX_DEVIATION latch) is `ABORT UNEXPECTED fault`: stop. |

**Non-OK cell statuses (main grid, exit 2, the run stops):** `ABORT` (a refused Hand move or arm, a fault, a MAX_DEVIATION latch, a STOP that ended past the top stop `T`, or an unexpected fault in the tail): the probe disarms while still streaming; read the row note, do NOT retry blind (a refused Hand move is never retried); fix the cause, then rerun the whole grid. `NO-STALL` (the `/fwd_fault_delay` call was refused or `fwd_fault_delays` did not rise by exactly 1, so the stall never happened): the cell proves nothing, the verdict is FAIL, check `fwd_fault_injection` is `'1'` with the peek and that `/link_status` is still publishing, then rerun. Ctrl-C disarms and writes the rows so far as `INTERRUPTED`, a FAIL.

**Residual risk, D = 160 ms.** The cap is 160 ms because the firmware's SETPOINT_STALE bound is 250 ms and the wire gap measured on loopback is D + 65 ms (about 225 ms at D = 160, only about 25 ms of margin; the 65 ms is a loopback figure only). Bench jitter could fault a D = 160 cell: the row shows `fault=1 (SETPOINT_STALE)` and the run aborts. If that happens: that is a datum, not a defect in the probe; Ctrl-C is already done by the probe; follow the stale-tail recovery below (clear errors, re-home on any drive error, park at 0.30), record the cell, and report to the owner, who decides whether to rerun with D = 140 as the highest grid point (not changed here).

**Stale-tail recovery, between the two tail cells (the probe prints these, it clears nothing itself):** (1) confirm the Hand is still and note its position (console `hand7` line or `/robot_state`); (2) keep the `.txt` and `.csv` and note `fault_state` from the peek; (3) `ros2 service call /clear_errors std_srvs/srv/Trigger`; (4) if the Hand drive shows any error or MISSING_ESTIMATE, re-home it first (`python tests/hardware/bench_hand_frame_bench.py home` is USB-only and expects the launch DOWN: stop the launch, home, relaunch with the same line as step 4 and wait 10 s); (5) park it `ros2 service call /hand_move_to jugglebot_interfaces/srv/SetFloat "{data: 0.3}"` and confirm 0.30 +- 0.02 rev and `fault_state` `'NONE'` with the peek; (6) run the `--tail-cell 2` command printed by the probe. If the first tail cell was clean there is no fault to recover from; run `--tail-cell 2` directly.

Pass criteria (the verdict page checks all): every planned cell ran OK (an ABORT, a NO-STALL cell whose
`/fwd_fault_delay` was refused or not counted, or a Ctrl-C makes the verdict FAIL); no STOP for D <= 66 ms
at any phase; no STOP for D <= 140 ms with no plan change; in EVERY main-grid cell no MAX_DEVIATION latch
and no FAULT (stale-tail cells have their own verdict); the hold starts within one frame period (25 ms) of
every STOP_EVENT (on the bench an upper bound: `/link_status` has only the forwarder-lifetime max);
recovery by disarm and re-arm alone, never CLEAR_ERRORS. The CSV's `latch_dev_rev` is the firmware's
`max_dev_value`, frozen at a MAX_DEVIATION latch crossing (0 = none), not comparable with the twin's
per-cell `dev_max_rev`. The stale tail (row 10) is data and is NOT part of this verdict or of the FEAT-73 pass: its own page only reports whether the SETPOINT_STALE E-stop came as expected.

Phase accuracy: the stall starts at the first frame read after the service round trip, so expect
+-25..50 ms of phase jitter; the CSV `stop_stroke_t` is the phase the STOP actually fell in.
Plan change IS possible on the bench (the probe is the plan source; a bounded 0.5 rev smoothstep on the
tentative tail, `--change-rev`).

**Record**: the verdict `.txt` and the CSV (per cell: STOP and kind, hold start and event-to-hold
latency, `fwd_lat_max_ms`, STOP_EVENT latency, final position, guard deviation, latch/fault, re-arm), the
bag id, `T`, the bridge console, and the first-STOP table beside the R1 prediction.

## 4. Abort and rollback

**Abort at once (the probe disarms and stops on the first two; Ctrl-C, then E-stop button if needed):**
any MAX_DEVIATION latch or `fault_state` != NONE; any Hand current above the cap; any STOP that ends past
the top stop `T` (the CSV `stop_final_p`; the probe aborts the run on it); a Hand that does not
hold after a STOP_EVENT. A Hand fault does not clear its homed flag: re-home after any MISSING_ESTIMATE.

**Not exercised here: the return to Stow.** FW 56 carries main's FW 55 Stow current limit (I-FW-23, 8 A per Leg,
FEAT-76), but that limit acts on Legs and the bench rig has only the Hand (no Legs, no Platform), so this sheet
cannot return anything to Stow. The Stow limit's Stows are unflown on FW 55 as well; the first robot Sitting on FW 56
(PS7) must include a Stow and confirm it still runs under 8 A (BridgeIdentity 56 / 15) and read the Leg
current in the bag, before any claim that FW 56 keeps FW 55's behaviour.

**Rollback to FW 55 (main):** launch DOWN, then
`cd /home/jetson/Desktop/Jugglebot && git status -sb && git rev-parse --short HEAD` (main, clean), then
`cd ros_ws/src/jugglebot/Teensy_code_canbridge`, then `pio run -e teensy41 -t upload` (bare). Main's host
(`colcon build` there) expects FW 55 / PROTOCOL 14; the bench-held branch's host expects 56 / 15, so a
mismatched pair is DARK (`link=NO_HEARTBEAT`, not a cable fault). Receipt, from main's tree with the launch DOWN: the identity command of section 0 item 2 prints `BridgeIdentity fw_version=55 protocol_version=14` (or, with main's launch up, the `/link_status` peek shows `bridge_fw_version` `'55 (proto 14)'`).
