---
id: FEAT-77
kind: feature
title: 'Release shape A/B: does the stepped release change Columns launch scatter'
status: inbox
created: '2026-12-04'
updated: '2026-12-04T10:54:25Z'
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
---

Does the Hand's release shape change launch scatter? A retrospective bag study found vertical launch scatter about doubled after the stepped release (C-HAND-5) landed on 2026-11-02, but heavily confounded. This is the controlled A/B: step (default) against continuous, interleaved in one Sitting. The shape is the `trajectory_node` parameter `release_acc_step` (logbook 2026-12-04-release-shape-parameter).

Planned offline on 2026-12-04 at today's limits: the continuous shape plans Apex 0.95 at 2866-3099 rev/s^2 (step 2484-2507) and brakes to 10.17-10.19 rev against the 10.45 rev catch prime (step 9.35 rev), because the C-HAND-6 top margin applies to the stepped brake only. That is the shape flown through 2026-11-01, but the Hand motor is worse now: watch the top of stroke.

Before the Sitting: merge, then `cd ros_ws && colcon build --packages-select jugglebot` and relaunch. The new parameter needs the rebuilt package. The launch defaults to the step; `release_acc_step:=false` starts on the continuous shape. Run `./run_tests.sh --full`.

Dress rehearsal, launch up with GUI and bag, robot unpowered: `ros2 param set /trajectory_node release_acc_step true`, nominate Columns at Apex 0.95 m through `/skills/nominate`; then the same after `ros2 param set /trajectory_node release_acc_step false`. Write down every refusal from both.

Switching arms: only between Attempts, `ros2 param set /trajectory_node release_acc_step true` (step) or `false` (continuous). The node refuses the change while a goal is live: wait and set it again. Check the `segment config: release_acc_step=` line in the launch log after each switch.

Memory: make one scratch copy with `python tools/memory_scratch.py <scratch>` and use it for both arms (one-Memory rule I-LEARN-1), Learner settings unchanged. Pre-release hold 0 (`pre_release_hold_s` 0.0).

## Sitting

- setup: level, armed, bb-fed
- why: Does the release shape (stepped against continuous) change Columns launch scatter at Apex 0.95 m with the hold and the Learner identical in both arms?
- do:
  - Rehearse both shapes (body above). Make the scratch Memory.
  - Flip a coin for the first arm. Fly blocks A B A B (repeat) of about 15 Columns Throws at Apex 0.95 m until each arm has 60 or more Throws, switching the parameter between Attempts.
  - Fly the continuous arm at Apex 0.95 m only: its plan tops out near 10.19 rev (the step arm near 9.35 rev) because the C-HAND-6 margin is off for that shape, against 10.45 rev (planner limit, the catch prime), the 10.50 rev firmware clip and the 10.70 rev hard stop.
  - Before the first continuous block, in a second terminal: `ros2 topic echo /hand_telemetry --field pos_meas > temp/logs/hand_pos_cont.txt` (and the same with `--field iq_meas` into `hand_iq_cont.txt`).
  - After the FIRST continuous block, Ctrl-C both and read the peaks: `grep -v -- '---' temp/logs/hand_pos_cont.txt | grep -v nan | sort -g | tail -1`. Abort the continuous arm, with a Stow, if the peak `pos_meas` exceeds 10.40 rev or if `iq_meas` sits at the Hand current limit (70 A, `hand_curr_limit_a`) at the top of the stroke.
  - Abort on any rehearsal refusal, Hand MISSING_ESTIMATE or MAX_DEVIATION, RELEASE_SHAPE_MIXED, or Hand motor temperature concern.
- pass: Shape matters if the vertical launch-speed variance, continuous over step, is at most 0.5 with a 95 % interval excluding 1; lateral variance per axis reported against the same rule. Analyse each arm with tools/probes/release_settle_bag_probe.py, scatter about each block's own mean.
- record: Coin result and block order, each block's arm, times and Throw count, every refusal or abort code, the bag names, the scratch Memory path (discarded after the Sitting: its rows mix both shapes and carry no shape tag), the peak `pos_meas` and `iq_meas` of the first continuous block, the Hand motor temperature after each block.
- minutes: 150
