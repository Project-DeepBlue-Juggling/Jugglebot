---
id: FEAT-77
kind: feature
title: 'Release shape A/B: does the stepped release change Columns launch scatter'
status: inbox
created: '2026-12-04'
updated: '2026-12-05T12:00:00Z'
owners: []
priority: medium
effort: m
hardware: robot
owner: hands
radius: subsystem
area: hand
blocked_by: []
links:
- 2026-12-04-release-shape-parameter
parent: learner-generalisation
filed_by: claude
night_skip: sitting
night_skip_on: '2026-12-05'
night_skip_note: Code merged 2026-12-04 (release_acc_step); the step/continuous A/B is flight-only. Its Sitting section is written.
---

Does the Hand's release shape change launch scatter? A retrospective bag study found vertical launch scatter about doubled after the stepped release (C-HAND-5) landed on 2026-11-02, but heavily confounded. This is the controlled A/B: step (default) against continuous, interleaved in one Sitting. The shape is the `trajectory_node` parameter `release_acc_step` (logbook 2026-12-04-release-shape-parameter).

Planned offline on 2026-12-04 at today's limits: the continuous shape plans Apex 0.95 at 2866-3099 rev/s^2 (step 2484-2507) and brakes to 10.17-10.19 rev against the 10.45 rev catch prime (step 9.35 rev), because the C-HAND-6 top margin applies to the stepped brake only. That is the shape flown through 2026-11-01, but the Hand motor is worse now: watch the top of stroke.

Before the Sitting: merge, then `cd ros_ws && colcon build --packages-select jugglebot_interfaces jugglebot` and relaunch. The parameter needs the rebuilt package, and since 2026-12-05 the shape also rides `trajectory/status` and the install request, so the interfaces package must be rebuilt too. The launch defaults to the step; `release_acc_step:=false` starts on the continuous shape. Run `./run_tests.sh --full`.

Dress rehearsal, launch up with GUI and bag, robot unpowered (the planning service moves nothing): set the shape on `trajectory_node`, then nominate Columns at Apex 0.95 m. Since 2026-12-05 `skills/nominate` plans with the shape `trajectory_node` holds, read off `trajectory/status`. The continuous reply names `continuous release (release_acc_step=false)`; the step reply names no shape. Write down every refusal from both.

Switching arms: one command, `ros2 param set /trajectory_node release_acc_step <true|false>`, between Attempts only; the next goal reads the shape at its start and nominates and plans with it. The node refuses the change while a plan streams or a solve is in flight: wait and set it again. Confirm with `ros2 param get /trajectory_node release_acc_step` and the `segment config: release_acc_step=` line in the launch log.

A change that lands in a pause inside an Attempt makes the next install refused `RELEASE_ACC_STEP`, naming both values: end that Attempt and start the next.

Memory: one scratch copy for both arms (one-Memory rule I-LEARN-1), Learner settings unchanged. Pre-release hold is 0 by default (`pre_release_hold_s` 0.000, launch default since 2026-10-31).

## Command sheet

Terminal 2 is the one sourced by the build line. Setup (launch, Homing, Level, Activate, Ball Butler) is the sequence of steps 3 to 9 of `map/sheets/2026-12-04-robot.yaml`; the GUI State minimap holds LEVELLING then ACTIVE:TRAJECTORY.

```
# build after the merge, then launch (Terminal 1 = launch, tee'd)
cd ~/Desktop/Jugglebot/ros_ws && source /opt/ros/foxy/setup.zsh && colcon build --packages-select jugglebot_interfaces jugglebot && source install/setup.zsh && cd ~/Desktop/Jugglebot
cd ~/Desktop/Jugglebot/ros_ws && source /opt/ros/foxy/setup.zsh && source install/setup.zsh && ros2 launch jugglebot jugglebot_launch.py 2>&1 | tee -ia ~/Desktop/Jugglebot/temp/logs/launch_<date>_1.log
timeout 5 ros2 topic echo /trajectory/status | grep -m1 release_acc_step   # expect 'true' or 'false' (Foxy has no --once); empty = stale interfaces build: rebuild both packages and relaunch before the continuous arm
ros2 param get /trajectory_node release_acc_step      # Boolean value is: True
# scratch Memory (no Attempt running), then point the stack at it
python tools/memory_scratch.py feat77-<date>          # then: python tools/memory_scratch.py --list
ros2 param set /skill_node plant_id feat77-<date>
ros2 param get /skill_node plant_id
# rehearse each shape (nothing moves; the continuous reply names release_acc_step=false)
ros2 param set /trajectory_node release_acc_step true
ros2 service call /skills/nominate jugglebot_interfaces/srv/SetString "{data: 'columns,apex_m=0.95,separation_mm=125,dwell_s=0.27'}"
ros2 param set /trajectory_node release_acc_step false
ros2 service call /skills/nominate jugglebot_interfaces/srv/SetString "{data: 'columns,apex_m=0.95,separation_mm=125,dwell_s=0.27'}"
ros2 param set /trajectory_node release_acc_step true   # back to the step before the first block, unless the coin says continuous
# one Attempt (the GUI Juggle panel does the same: Columns, Sep. 125, Apex 0.95, Dwell 0.27, Throws 21)
ros2 action send_goal /jugglebot/juggle jugglebot_interfaces/action/Juggle "{pattern: columns, apex_m: 0.95, separation_mm: 125.0, dwell_s: 0.27, num_cycles: 21}" --feedback
# after the Sitting, after Stow and Ctrl-C of the launch: a relaunch starts on the step again (launch default true)
python tools/memory_scratch.py --list
python tools/probes/release_settle_bag_probe.py run ~/Desktop/rosbags/<bag>
```

- **Attempt and block.** Working point of the recent Columns rows: Sep. 125, Dwell 0.27, Throws 21 (a 21-Throw Attempt reads `COMPLETED (20/20 caught)`). A block is one Attempt (about 20 Throws): three Attempts per arm give the 60 Throws, so A B A B A B. Stop an Attempt early by cancelling the goal (Ctrl-C of `send_goal`).
- **Scratch Memory took.** At goal start the log prints `learner: ...; rows N (...)`, where N is the row count `memory_scratch.py --list` shows for the scratch plant (the copy of `jugglebot` has 7376 rows on 2026-12-04, plus what the Attempts add).
- **Shape per block, no note needed.** The bag does not record `/parameter_events` and Memory rows carry no shape tag. The launch log does: each switch prints `segment config: release_acc_step=<bool>` with a clock time, and the launch start prints `release_acc_step <bool>`. Write down each Attempt's start and end clock time anyway, and read the shape of an Attempt from the last such line before it.
- **Hand peak, no echo needed.** `/hand_telemetry` is already in the bag, and the launch writes the Hand's full-rate position to `temp/hand_capture/hand_capture_<launch time>.csv` (one file per launch, flushed every 0.5 s while it runs, `pos_rev` on `telem` rows, `iq_measured` on `diag` rows). The one-liner in the Sitting steps reads the peak since `T0`.
- **Hand current caution.** The GUI Hand chart (units button on rev) shows the position live. `iq_measured` arrives only on diag frames, about 4 Hz, so its peak is a lower bound and cannot show the current limit. The 10.40 rev criterion, the stall guard and MAX_DEVIATION are the guards. For scale: the stepped arm's whole-launch peak was 10.096 rev in `hand_capture_20261202_223653.csv`.

## Sitting

- setup: level, armed, bb-fed
- why: Does the release shape (stepped against continuous) change Columns launch scatter at Apex 0.95 m with the hold and the Learner identical in both arms?
- do:
  - Rehearse both shapes (the continuous reply must name `release_acc_step=false`), make the scratch Memory and point `plant_id` at it (body, Command sheet).
  - Flip a coin for the first arm. Fly blocks A B A B (repeat), one Columns Attempt each (Throws 21, about 20 Throws), at Apex 0.95 m until each arm has 60 or more Throws, switching `release_acc_step` between Attempts (never mid-goal).
  - Fly the continuous arm at Apex 0.95 m only: its plan tops out near 10.19 rev (the step arm near 9.35 rev) because the C-HAND-6 margin is off for that shape, against 10.45 rev (planner limit, the catch prime), the 10.50 rev firmware clip and the 10.70 rev hard stop.
  - Before each block, in a second terminal, set the start time: `T0=$(date +%s)`. Fly the block as an Attempt (body, Command sheet) and write the clock times down.
  - After the FIRST continuous block, with the launch up: `awk -F, -v t0=$T0 'NR>1&&$2>=t0{if($3=="telem"&&$5>p)p=$5;if($3=="diag"){a=($8<0?-$8:$8);if(a>q)q=a}}END{printf "peak pos %.3f rev, peak |iq| %.1f A\n",p,q}' $(ls -t ~/Desktop/Jugglebot/temp/hand_capture/*.csv|head -1)`.
  - Abort the continuous arm, with a Stow, if that peak position exceeds 10.40 rev or if the Hand current sits at the current limit (70 A, `hand_curr_limit_a`) at the top of the stroke (the readout's current is sampled at about 4 Hz: also watch the GUI Hand chart and listen).
  - Afterwards, with the Platform down: `ros2 param set /skill_node plant_id jugglebot`, read it back with `ros2 param get /skill_node plant_id`, and `ros2 param set /trajectory_node release_acc_step true`.
  - Abort on any rehearsal refusal, Hand MISSING_ESTIMATE or MAX_DEVIATION, RELEASE_SHAPE_MIXED, or Hand motor temperature concern.
- pass: Shape matters if the vertical launch-speed variance, continuous over step, is at most 0.5 with a 95 % interval excluding 1; lateral variance per axis reported against the same rule. Analyse each arm with tools/probes/release_settle_bag_probe.py, scatter about each block's own mean.
- record: Coin result and block order, each block's arm, times and Throw count, every refusal or abort code, the bag names, the scratch Memory path (discarded after the Sitting: its rows mix both shapes and carry no shape tag), the peak position and current readout of the first continuous block, the Hand motor temperature after each block.
- minutes: 150
