# FW 56 bench B1 (the stall work, called FW 54 before 2026-12-03): flash the bridge, stall the Hand stream on the BENCH rig, read the verdict

FW 56 / PROTOCOL 15: each 40 Hz Setpoint frame carries 7 Knots (25 ms apart), 4 committed, so the
firmware rides through a late frame; a frame too late still stops the Hand, the firmware sends a
STOP_EVENT and the stream forwarder (`stream_forwarder:=true`) holds the stopped group so the Hand
MAX_DEVIATION guard (2.5 rev) cannot latch. The forwarder releases every hold at its own arm edge (BUG-182
fix: on 2026-12-05 the firmware's disarm-edge STOP landed after the hold-clear cutoff in 7 of 70 disarms, was held
into the next arm and slewed the armed Hand 0.30 -> 2.376 rev three times). **This sitting re-flies the stall grid
to show that fix on the bench** before the robot flies FW 56. Items: FEAT-73 (the stall validation) and BUG-182
(its `## Sitting` pass and record are what this probe answers). Entry:
`logbook/2026-11-29-fw54-deep-frames-stop-event-and-forwarder-hold.md`. The branch is held (main's host
expects FW 55 / PROTOCOL 14, this branch's host FW 56 / 15): host and firmware change together, so the sitting
ends by rolling back (section 5).

**Standing rules.** One bridge board serves the bench AND the robot: the bench is the ONLY rig this
sheet touches; never flash the bench-sysid firmware to the robot; the bench Hand has a SHORTER stroke
than the robot's with the same current cap, and `stroke_cut` knows only the production clip, so the
top stop is found FIRST (item 6); never Home with a Platform posed (the bench has none; if the robot is
on the bridge, Stow to Idle first). Tell the owner at the start: if your physical intuition disagrees
with this framing, that is load-bearing signal, say so.

**What changed since the 2026-12-05 run (read this first).** (1) The probe counted the firmware's RESUME for the
PREVIOUS cell's disarm STOP as this cell's stop; it now sorts every STOP_EVENT by its own entry time: a **stall STOP**
is a non-RESUME event with entry between the stroke clock and the disarm request, the **disarm-edge STOP** (entry after
the disarm request, 137-147 ms later, in EVERY cell) and a **RESUME at arm** are separate columns and never the stop.
(2) A new **HIJACK** status: the probe reads `/hand_telemetry`; if the Hand is not within 0.10 rev of the stroke start
from the arm request to the stroke clock, or does not reach the planned top (within 0.2 rev) in a cell with no stall
STOP, the cell is HIJACK. (3) The pass line is BUG-182's: no stall STOP up to 120 ms at any phase with the plan
unchanged. (4) **There is no stale tail**: the bridge caps the injected delay at 300 ms and the firmware's
SETPOINT_STALE E-stop is only guaranteed from a 350 ms gap, so the bench cannot show it (the D = 200 and 240 cells
of 2026-12-05 never faulted, BUG-181); the E-stop stays covered by the firmware native test.

## 1. Prerequisites (before anything is powered, in this order)

**Order matters twice.** The pre-flash identity read (item 2) runs from MAIN's tree before any checkout of this
branch: this branch's host is PROTOCOL 15 and cannot decode a PROTOCOL 14 board (`decode_frame` rejects every
frame of a different protocol version, the identity frame included), so a read taken after the checkout shows a
dark link, never the version. And the top stop (item 6) is measured before ANY `--top-stop` command below,
the twin dry-run included: `T` is the operator's own reading from this sitting, never a remembered value (10.40
below is a worked example only).

1. `bash -c 'source tools/lib/live_session.sh && live_session; echo rc=$?'` (in `~/Desktop/Jugglebot`) is `rc=1`: no live session.
2. **Pre-flash identity read.** On `main`, launch DOWN, nothing else on the UDP link, `cd ~/Desktop/Jugglebot && git status -sb` shows `## main...origin/main` clean, then read the image on the board:
   `source ~/Desktop/PDJ_venv/venv/bin/activate && python -c "import time; from teensy_link.client import TeensyLinkClient; from teensy_link import protocol as p; r=[]; c=TeensyLinkClient(); c.start(); c.subscribe(int(p.MsgType.BRIDGE_IDENTITY), lambda t,s,pl,a: r.append(p.BridgeIdentity.unpack(pl))); time.sleep(4); c.stop(); print('BridgeIdentity fw_version=%d protocol_version=%d' % (r[-1].fw_version, r[-1].protocol_version) if r else 'NO BridgeIdentity decoded in 4 s: board dark, launch still up, or a protocol skew')"`
   Expect `BridgeIdentity fw_version=55 protocol_version=14` (main's Stow-current-limit image). Anything else, including the NO line: stop and ask the owner. (`tools/teensy_link_bridge.py --duration 15` is NOT this check: in daemon mode it never prints the identity, only a `[summary]` counter line.)
3. **Build.** Only now check out this branch (`sitting/fw56-bench-r3`): `git status -sb` clean in its checkout. Then
   `python config/generate_config.py` (the branch carries `frame_knots: 7` and `committed_knots: 4` in `config/hardware_config.yaml`; defaults are 3 / 3), `git status -sb` shows no modified file afterwards, then
   `cd ros_ws && colcon build --packages-select jugglebot_interfaces jugglebot && source install/setup.zsh`
   (inside `bash -c` use `setup.bash`). The fault hook adds NO interface: `/fwd_fault_delay` is a
   `jugglebot_interfaces/srv/SetFloat`, `data` = delay in ms (<= 300).
4. Power the bench Hand (ODrive USB to the Jetson through the isolator, launch DOWN, Cup empty, E-stop button in hand) and read it: `python tests/hardware/bench_hand_frame_bench.py status` (one line, state 1 IDLE, err 0x0; the position is `pos`, in rev).
5. **HOME it:** `python tests/hardware/bench_hand_frame_bench.py home` (drives DOWN at 3 rev/s, stops on the bottom stop, sets the reference, ends IDLE; E-stop if it moves up). `status` then reads about -0.10 rev. Home again after ANY drive restart.
6. **Measure the TOP STOP, `T`**: Hand IDLE after the home, slide the carriage up to the top stop by hand, hold it there and run `python tests/hardware/bench_hand_frame_bench.py status`; the `pos` is `T` rev. Record it. The bench span is shorter than the robot's 10.81 rev. Use this `T` for every `--top-stop` in this sheet.

## 2. Twin dry-run at YOUR `T`, and the gating tests (offline; before the flash)

| # | Row | Command | Pass |
|---|---|---|---|
| R1 | The whole procedure on the twin | `source ~/Desktop/PDJ_venv/venv/bin/activate && python tools/probes/fw54_bench_stall.py --dry-run --top-stop T --grid reduced`, then the same without `--grid` (the full grid) | Wire check `-> ok`; table in `temp/probes/fw54_bench_stall_dryrun_*.csv/.txt`; exit 0. **Expected** (twin, 7/4, hold on, `--no-wire-check --top-stop 10.40`, run 2026-12-05 on this build; `20 of 20` reduced, `48 of 48` full): the header reads `PASS` and ALL FOUR criterion lines PASS (every planned cell ran OK and its stroke ran; no stall STOP for D <= 120 ms at any phase with the plan unchanged; no MAX_DEVIATION latch and no Fault; recovery by disarm and re-arm alone). First stall STOP delay D (ms), nochg / chg: peak-up 140 / 140, slow-top 160 / 140 (full adds down 140 / 140); worst twin deviation 0.524 rev (guard 2.5). The INFO line `Hand group refusal latch` lists 4 cells (reduced) or 8 (full), all D140 or D160: not a MAX_DEVIATION latch and not a criterion. The disarm-edge, RESUME-at-arm and arm-release INFO lines read `n/a (twin)` / `not reported`; `forwarder holds with NO stall STOP event` reads `none`. At your own `T` the cells and numbers may move by one grid step; the SHAPE must hold. **Stop condition:** any criterion FAILs, any cell is not OK, or a stall STOP appears at D <= 120 unchanged: stop and ask the owner. |
| R2 | The gating tests | `pytest tests/ros/test_teensy_bridge_node_fault_injection.py tests/motion/test_fw54_bench_stall_probe.py tests/teensy_link/test_stream_forwarder.py tests/teensy_link/test_stream_forwarder_hold.py -q` | All pass. |

## 3. Flash and launch checks (launch DOWN, nothing else on the UDP link)

| # | Step | Receipt |
|---|---|---|
| F1 | Launch DOWN: `cd ~/Desktop/Jugglebot/ros_ws/src/jugglebot/Teensy_code_canbridge` (this branch's checkout, `git status -sb` clean). | The item 2 line was `fw_version=55 protocol_version=14`. Anything else: stop and ask. |
| F2 | **Flash FW 56:** `pio run -e teensy41 -t upload` (bare, no compound line; the only USB Teensy is the bridge; NEVER the bench-sysid image) | Upload completes. |
| L1 | Injection REFUSED without the marker: `ros2 launch jugglebot jugglebot_launch.py stream_forwarder:=true stream_forwarder_fault_injection:=true` | The bridge node exits at startup with `stream_forwarder_fault_injection='true' REFUSED`. |
| L2 | Injection off by default: `ros2 launch jugglebot jugglebot_launch.py stream_forwarder:=true`, then (after 10 s) `ros2 service list \| grep -c fwd_fault` and the `/link_status` peek below | The count prints 0 (no `/fwd_fault_delay`); the peek shows `fwd_fault_injection` `'0'` and `bridge_fw_version` `'56 (proto 15)'`. |
| L3 | **Bench launch** (motor power OFF): `ros2 launch jugglebot jugglebot_launch.py stream_forwarder:=true stream_forwarder_fault_injection:=bench-only-i-understand bench_stream_probe:=true`; after 10 s run the peek | The peek prints `bridge_fw_version` `'56 (proto 15)'`, `rig_bench` `'1'`, `fwd_fault_injection` `'1'`, `stream_forwarder` `'1'`, `fwd_event_socket` `'1'`, `fault_state` `'NONE'`; the launch log shows `BRIDGE_FW_CHECK: OK` and a fresh WARN `FAULT INJECTION ARMED`. |

**The `/link_status` peek (used by L2, L3 and the preflight).** Do NOT use `ros2 topic echo /link_status | head`
or `| grep`: one message is about 140 keys (about 280 lines), `head` closes the pipe mid-message (`BrokenPipeError`) and a
`timeout`-killed pipeline loses grep's buffered output. This prints only the wanted keys of the first message, and
waits up to 20 s because Foxy discovery of a freshly started node takes several seconds (launch up for 10 s first).
Run it in the shell where the workspace is sourced, with the venv active:

```
python3 -c "import sys,rclpy; from diagnostic_msgs.msg import DiagnosticStatus as D; rclpy.init(); n=rclpy.create_node('ls_peek'); m=[]; n.create_subscription(D,'/link_status',m.append,10); any(rclpy.spin_once(n,timeout_sec=0.5) or m for _ in range(40)); print({k.key:k.value for k in m[0].values if k.key in sys.argv[1:]} if m else 'NO /link_status message in 20 s (launch not up, or not yet discovered)')" fwd_fault_injection bridge_fw_version rig_bench stream_forwarder fwd_event_socket fault_state fwd_hold_arm_releases
```

It prints one dict, for example `{'bridge_fw_version': '56 (proto 15)', 'rig_bench': '1', 'fwd_fault_injection': '1', 'stream_forwarder': '1', 'fwd_event_socket': '1', 'fault_state': 'NONE', 'fwd_hold_arm_releases': '0'}`
(the order varies; `stream_forwarder` is absent when the forwarder is off). A line starting `NO /link_status` means no
message arrived in 20 s (launch not up, or another `ROS_DOMAIN_ID`): wait and run it again before concluding anything.

## 4. Bench rows (motor power ON, `rig_bench: 1`, Hand homed by item 5)

Nothing needs STANDBY here. Row 6's `/hand_move_to` runs the firmware's own activate ladder for the
Hand and leaves it in Closed-loop at the target; the probe then arms and disarms the Setpoint output
itself (`/set_setpoint_output`), and the bridge's arm check does not consult the orchestrator mode.

Known roughness (bench Sitting 2026-12-05, evening): the plan-change cells are rough by the probe's own
making. Its synthetic change is a 0.5 rev jump over 60 ms with the velocity not clamped; it drove the
bench Hand to 39 A and commanded 70 rev/s, with a jerk at the top and a shake on the way down. That is
not the firmware and not a stall STOP. Left as is by owner decision; soften it before any new use.

Console captured to `temp/logs/` for the whole run; launch UP with the bag recording. Probe outputs
land in `temp/probes/`. The probe owns `:5557`. trajectory_node binds that
port at startup in every mode, so the launch carries `bench_stream_probe:=true`, which starts neither
trajectory_node nor skill_node; the probe's preflight trial-binds the port and refuses otherwise.
BENCH ONLY: with that argument nothing on the host plans or streams.

| # | Row | Command | Pass |
|---|---|---|---|
| 6 | Park at the stroke start | `ros2 service call /hand_move_to jugglebot_interfaces/srv/SetFloat "{data: 0.3}"` | Hand reads 0.30 +- 0.02 rev, disarmed. |
| 7 | **Preflight** (launch UP, loaded: bag recording, GUI up; motor power may be ON) | `python tools/probes/fw54_bench_stall.py --validate-only --top-stop T` | Prints the stroke and `validate-only: all preflight checks pass`; any refusal (FW identity, `fwd_fault_injection`, `rig_bench`, `fault_state`, no event socket, `:5557` already bound) is listed ALL AT ONCE. A rung that has not passed this on the loaded Jetson is not on the sheet. |
| 8 | **Reduced grid** first (20 cells: peak-up and slow-top x D 30, 66, 100, 140, 160 ms x plan change no/yes; about 2-2.5 min) | `python tools/probes/fw54_bench_stall.py --top-stop T --grid reduced \| tee temp/logs/fw54_b1_reduced.txt` | The header reads `(bench, 20 of 20 planned cells): PASS`, exit 0. Every cell line shows `ran=1`; `stall_stop=0` for every D <= 120 unchanged. Exit 1: read which criterion line FAILs and stop (see below). Exit 2: a cell was ABORT, NO-STALL, HIJACK or NO-TELEMETRY: stop. |
| 9 | **Full grid**, the FEAT-73 / BUG-182 verdict (48 cells: 3 phases x 8 delays 30, 50, 66, 80, 100, 120, 140, 160 ms x plan change no/yes; about 5-5.5 min). Only after row 8 passed. | `python tools/probes/fw54_bench_stall.py --top-stop T \| tee temp/logs/fw54_b1_full.txt` | The header reads `(bench, 48 of 48 planned cells): PASS`, exit 0. |

**What the verdict lines mean (they quote BUG-182's pass).** (1) `every one of the N planned cells ran OK and its stroke ran`: no ABORT, NO-STALL, HIJACK or NO-TELEMETRY cell and none missing, and in each the Hand peaked within 0.2 rev of the planned top, less the 0.5 rev `--change-rev` in a plan-change cell (or a stall STOP or a predicted forwarder hold explains a short peak). (2) `no stall STOP for D <= 120 ms at any phase with the plan unchanged`: the firmware's non-RESUME STOP_EVENTs with entry between the stroke clock and the disarm request, by the event's own entry time. Cells with D > 120 or a plan change may STOP: that is data, printed as the first-stall-STOP table. (3) `no MAX_DEVIATION latch and no Fault`. (4) `recovery by disarm and re-arm alone (no CLEAR_ERRORS)`. The INFO lines are the record BUG-182 asks for: the disarm-edge STOP count (one per cell is the firmware's normal lane-cover expiry at rest), RESUME events seen at an arm, and `fwd_hold_arm_releases` (arm edges that dropped a hold, stop or pending group; `not reported` means the build lacks the key), the stall STOP entry relative to the `/fwd_fault_delay` call, which cells had a forwarder hold with NO stall STOP event (a predicted hold: the Hand stops short and the peak check is waived for that cell; record it, it is the BUG-182 `record:` question about the slow-top 100 ms plan-change cell), and whether any stall STOP took a hold (the hold-latency figure is a forwarder-lifetime upper bound, not a criterion).

**Non-OK cell statuses (the run stops, exit 2):**
- `HIJACK`: the Hand was not where the stream put it. Either it left the stroke start before the stroke clock (the BUG-182 signature: a slew at about 1 rev/s to an old position while armed; the probe disarms at once streaming a hold at the start and prints `Do NOT re-run`), or it was not at the start at the arm reply, or it did not reach the planned top in a cell with no stall STOP. The CSV columns `hand_at_arm_rev`, `hand_pre_t0_dev_rev`, `hand_peak_rev`, `hand_end_rev` and the row note say where it went. **What the operator does: Ctrl-C is not needed (the probe has already disarmed); read the status line and the note, do NOT re-run, keep the `.txt`, the `.csv` and the console, stand down (stop the launch) and roll back (section 5).** A Hand that moved while armed is a datum for the owner, not something to retry.
- `NO-TELEMETRY`: no `/hand_telemetry` sample by the arm reply, so the stroke cannot be verified. Same response: do not re-run; check the launch is publishing the Hand, stand down.
- `ABORT` (a refused Hand move or arm, a fault, a MAX_DEVIATION latch, a STOP that ended past the top stop `T`): the probe disarms while still streaming; read the row note, do NOT retry blind (a refused Hand move is never retried); fix the cause, then rerun the whole grid.
- `NO-STALL` (the `/fwd_fault_delay` call was refused or `fwd_fault_delays` did not rise by exactly 1, so the stall never happened): the cell proves nothing, the verdict is FAIL; check `fwd_fault_injection` is `'1'` with the peek and that `/link_status` is still publishing.
- Ctrl-C disarms and writes the rows so far as `INTERRUPTED`, a FAIL.

**Residual risk, D = 160 ms.** The cap is 160 ms because the firmware's SETPOINT_STALE bound is 250 ms and the wire gap measured on loopback is D + 65 ms (about 225 ms at D = 160, only about 25 ms of margin; the 65 ms is a loopback figure only). Bench jitter could fault a D = 160 cell: the row shows `fault=1 (SETPOINT_STALE)` and the run aborts. That is a datum, not a defect in the probe: the probe has disarmed; do not clear errors and re-run blind, report to the owner.

Phase accuracy: the stall starts at the first frame read after the service round trip, so expect
+-25..50 ms of phase jitter; the CSV `stop_stroke_t` is the phase the stall STOP actually fell in and
`stop_after_fault_ms` its entry relative to the fault call.
Plan change IS possible on the bench (the probe is the plan source; a bounded 0.5 rev smoothstep on the
tentative tail, `--change-rev`).

**CSV columns:** `phase delay_ms plan_change status stop stop_kind stop_group stop_after_fault_ms stop_stroke_t stop_final_p stop_event_lat_ms hold_started ev_to_hold_ms_ub dev_max_rev latch_dev_rev latch refusal_latch fault fault_state rearm_ok fwd_lat_max_ms disarm_stop disarm_stop_after_ms resume_at_arm carryin_stop stroke_ran hand_at_arm_rev hand_pre_t0_dev_rev hand_peak_rev hand_end_rev arm_releases note`.

**Record**: the verdict `.txt` and the CSV, the console tees, the bag id, `T`, the bridge console, and the first-stall-STOP table beside the R1 prediction.

## 5. Stand down, abort and roll back

**Stand down:** after row 9 (or after any non-OK status), stop the launch. **Abort at once (the probe disarms and stops on the first two; Ctrl-C, then E-stop button if needed):**
any MAX_DEVIATION latch or `fault_state` != NONE; any Hand current above the cap; any STOP that ends past
the top stop `T` (the CSV `stop_final_p`; the probe aborts the run on it); a Hand that moves when it should hold
(HIJACK). A Hand fault does not clear its homed flag: re-home after any MISSING_ESTIMATE.

**Not exercised here: the return to Stow.** FW 56 carries main's FW 55 Stow current limit (I-FW-23, 8 A per Leg,
FEAT-76), but that limit acts on Legs and the bench rig has only the Hand (no Legs, no Platform), so this sheet
cannot return anything to Stow. The first robot Sitting on FW 56 (PS7) must include a Stow and confirm it still
runs under 8 A (BridgeIdentity 56 / 15) and read the Leg current in the bag, before any claim that FW 56 keeps
FW 55's behaviour.

**Roll back to FW 55 (main), launch DOWN:** `cd /home/jetson/Desktop/Jugglebot && git status -sb && git rev-parse --short HEAD` (main, clean), then
`cd ros_ws/src/jugglebot/Teensy_code_canbridge`, then `pio run -e teensy41 -t upload` (bare). Main's host
(`colcon build` there) expects FW 55 / PROTOCOL 14; the bench-held branch's host expects 56 / 15, so a
mismatched pair is DARK (`link=NO_HEARTBEAT`, not a cable fault). **Receipt, which the operator pastes into the sheet's note for this step:**
from main's tree with the launch DOWN, run the identity command of item 2; it must print `BridgeIdentity fw_version=55 protocol_version=14`.
Paste that line verbatim (or the NO line, if that is what it printed) into the Sitting sheet note. Without that pasted line the rollback is unconfirmed.
