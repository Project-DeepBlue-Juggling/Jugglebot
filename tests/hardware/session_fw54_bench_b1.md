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

## 0. Prerequisites (before anything is powered)

1. `git status -sb` clean in the held branch's checkout (`offline/stall-fw56-int`, the 2026-12-03 merge of `offline/stall-fw54-int` with main's FW 55, or a later merge).
2. `python config/generate_config.py` with `frame_knots: 7` and `committed_knots: 4` in
   `config/hardware_config.yaml` (defaults are 3 / 3), regenerated files staged.
3. `cd ros_ws && colcon build --packages-select jugglebot_interfaces jugglebot && source install/setup.zsh`
   (inside `bash -c` use `setup.bash`). The fault hook adds NO interface: `/fwd_fault_delay` is a
   `jugglebot_interfaces/srv/SetFloat`, `data` = delay in ms (<= 300).
4. `bash -c 'source tools/lib/live_session.sh && live_session; echo rc=$?'` is `rc=1` (no live session).
5. The board is expected to be on **FW 55 / PROTOCOL 14** (main's Stow-current-limit image, flashed 2026-12-03),
   not FW 53. Confirm it in step 2 before flashing; a board on anything else is a surprise, so stop and ask the owner.

## 1. Dress rehearsal (nothing powered; launch down for the offline rows)

| # | Row | Command | Pass |
|---|---|---|---|
| R1 | The whole procedure on the twin | `source ~/Desktop/PDJ_venv/venv/bin/activate && python tools/probes/fw54_bench_stall.py --dry-run --top-stop 6.0` | Wire check `-> ok`; table written to `temp/probes/fw54_bench_stall_dryrun_*.csv/.txt`. **Read the printed first-STOP table: it is the prediction for THIS stroke** (twin, 7/4, hold on): first unchanged STOP 138-144 ms, changed 140 ms on the 30-160 ms grid (the T = 6.0 dry-run of 2026-12-05), worst deviation ~0.16 rev, no latch. At the bench's measured T = 10.45 the twin also fails down/D140 and shows Hand group refusal latches (an INFO line, not a MAX_DEVIATION latch): regenerate the prediction at your T. Criterion 2 (no STOP to 140 ms unchanged) fails by 2 ms at peak-up in the twin; rule below. |
| R2 | The gating tests | `pytest tests/ros/test_teensy_bridge_node_fault_injection.py tests/motion/test_fw54_bench_stall_probe.py tests/teensy_link/test_stream_forwarder.py tests/teensy_link/test_stream_forwarder_hold.py -q` | All pass. |
| R3 | Injection REFUSED without the marker | `ros2 launch jugglebot jugglebot_launch.py stream_forwarder:=true stream_forwarder_fault_injection:=true` | The bridge node exits at startup with `stream_forwarder_fault_injection='true' REFUSED`. |
| R4 | Injection off by default | `ros2 launch jugglebot jugglebot_launch.py stream_forwarder:=true` then `ros2 service list \| grep fwd_fault` | No `/fwd_fault_delay`; `/link_status` `fwd_fault_injection: 0`. |
| R5 | Validate-only against the live bridge (launch UP, bench board powered, motor power OFF) | `ros2 launch jugglebot jugglebot_launch.py stream_forwarder:=true stream_forwarder_fault_injection:=bench-only-i-understand bench_stream_probe:=true`, then `python tools/probes/fw54_bench_stall.py --validate-only --top-stop <T>` | Prints the stroke and `validate-only: all preflight checks pass`; any refusal (FW identity, `fwd_fault_injection`, `rig_bench`, `fault_state`, no event socket, `:5557` already bound) is listed ALL AT ONCE. A rung that has not passed R5 on the loaded Jetson (bag recording, GUI up) is not on the sheet. |

Rule for criterion 2: the bound is `--unchanged-bound-ms` (default 140). If the bench shows a STOP only
at a cell the R1 table also shows a STOP, that is the prediction confirmed, not a defect; any STOP the
R1 table does not predict is a FAIL.

## 2. Flash and bring-up (launch DOWN, nothing else on the UDP link)

| # | Step | Receipt |
|---|---|---|
| 0 | HOME the bench Hand, launch DOWN, ODrive USB to the Jetson through the isolator, Cup empty, E-stop button in hand: `python tests/hardware/bench_hand_frame_bench.py home` (the script the bench-hand Sittings use: drives DOWN at 3 rev/s, stops on the bottom stop, sets the reference, ends IDLE). E-stop if it moves up. | Ends IDLE on the bottom stop reading -0.10 rev (`python tests/hardware/bench_hand_frame_bench.py status`). `/hand_move_to` has no homed gate, so this row is the only thing that makes 0.30 rev mean 0.30 rev. Home again after ANY drive restart (power cycle or save): a restart loses the reference and latches the bridge CAN_BUS_DOWN, which step 3 (the flash) clears. |
| 1 | Find the TOP STOP: Hand de-energised, slide the carriage to the top stop by hand, read the encoder (`/robot_state` or the console `hand7` line). Record `T` rev. | Bench span shorter than the robot's 10.81 rev. Use `--top-stop T` everywhere below. |
| 2 | Read the image on the board BEFORE flashing (launch DOWN, nothing else on the UDP link): `python tools/teensy_link_bridge.py --duration 15`, then `cd ~/Desktop/Jugglebot/ros_ws/src/jugglebot/Teensy_code_canbridge` (the held branch's checkout) | The BridgeIdentity reads fw_version=55, protocol_version=14 (the pre-flash image). Anything else: stop and ask. |
| 3 | `pio run -e teensy41 -t upload` (bare, no compound line; the only USB Teensy is the bridge; NEVER the bench-sysid image) | Upload completes. |
| 4 | `ros2 launch jugglebot jugglebot_launch.py stream_forwarder:=true stream_forwarder_fault_injection:=bench-only-i-understand bench_stream_probe:=true` (motor power OFF); `timeout 5 ros2 topic echo /link_status \| head -120` | `bridge_fw_version: 56 (proto 15)`, `BRIDGE_FW_CHECK: OK`, `rig_bench: 1`, `fwd_fault_injection: 1`, `fwd_event_socket: 1`, `fault_state` NONE. Fresh WARN `FAULT INJECTION ARMED` in the log. |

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
| 8 | Reduced grid first (20 cells, D <= 160 ms) | `python tools/probes/fw54_bench_stall.py --top-stop T --grid reduced \| tee temp/logs/fw54_b1_reduced.txt` | Exit 0; no abort. |
| 9 | Full grid (48 cells: 3 phases x 8 delays 30-160 ms x plan change no/yes) | `python tools/probes/fw54_bench_stall.py --top-stop T \| tee temp/logs/fw54_b1_full.txt` | Exit 0, or only the criterion-2 cell the R1 table predicted. |
| 10 | Stale tail, LAST and only on request (2 cells: peak-up D = 200 then 240, no plan change) | `python tools/probes/fw54_bench_stall.py --top-stop T --grid stale-tail \| tee temp/logs/fw54_b1_tail.txt` | EXPECTS the firmware SETPOINT_STALE E-stop (250 ms; wire gap about D + 65 ms). The probe records it as `STALE-EXPECTED`, disarms, never clears errors or moves the Hand, and stops after the first faulted cell, printing the operator's steps (clear errors, re-home on any drive error, park at 0.3, then `--tail-cell N`). Any other fault is an abort. |

Pass criteria (the verdict page checks all): every planned cell ran OK (an ABORT, a NO-STALL cell whose
`/fwd_fault_delay` was refused or not counted, or a Ctrl-C makes the verdict FAIL); no STOP for D <= 66 ms
at any phase; no STOP for D <= 140 ms with no plan change; in EVERY main-grid cell no MAX_DEVIATION latch
and no FAULT (stale-tail cells have their own verdict); the hold starts within one frame period (25 ms) of
every STOP_EVENT (on the bench an upper bound: `/link_status` has only the forwarder-lifetime max);
recovery by disarm and re-arm alone, never CLEAR_ERRORS. The CSV's `latch_dev_rev` is the firmware's
`max_dev_value`, frozen at a MAX_DEVIATION latch crossing (0 = none), not comparable with the twin's
per-cell `dev_max_rev`.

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
mismatched pair is DARK (`link=NO_HEARTBEAT`, not a cable fault). Receipt: `bridge_fw_version: 55 (proto 14)`.
